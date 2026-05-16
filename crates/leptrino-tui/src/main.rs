//! Terminal UI for Leptrino 6-axis force/torque sensors.
//!
//! Streams readings from a Leptrino CFS-series sensor and renders them as
//! live bars with engineering-unit conversion. A background thread owns the
//! serial port; the main thread drives the ratatui render loop and forwards
//! keystrokes to the sensor thread over a channel.
//!
//! Keys:
//!   q / Esc          quit
//!   z                tare
//!   c                clear tare
//!   r                restart stream
//!   l                toggle low-pass filter on/off
//!   + / =            increase LPF cutoff
//!   - / _            decrease LPF cutoff

use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use clap::Parser;
use leptrino::protocol::ForceTorqueRaw;
use leptrino::{DEFAULT_BAUD, Leptrino};
use ratatui::{
    DefaultTerminal, Frame,
    crossterm::event::{self, Event, KeyCode, KeyEventKind},
    layout::{Constraint, Direction, Layout, Rect},
    style::{Color, Modifier, Style},
    text::{Line, Span},
    widgets::{Block, Borders, Gauge, Paragraph},
};

/// Allowed range for the LPF cutoff in Hz.
const LPF_MIN_HZ: f32 = 10.0;
const LPF_MAX_HZ: f32 = 1200.0;

#[derive(Parser, Debug, Clone)]
#[command(
    name = "leptrino-tui",
    about = "Live TUI for Leptrino 6-axis force/torque sensors"
)]
struct Args {
    /// Serial device path (RS-422 ⇄ USB)
    #[arg(long, default_value = "/dev/ttyUSB0")]
    device: String,
    /// Baud rate
    #[arg(long, default_value_t = DEFAULT_BAUD)]
    baud: u32,
    /// Per-axis rated capacity: Fx,Fy,Fz,Mx,My,Mz (N for forces, N·m for moments).
    /// When omitted, only raw counts are shown.
    #[arg(long, value_parser = parse_rated)]
    rated: Option<[f32; 6]>,
    /// Initial low-pass-filter cutoff in Hz (range 10–1200). 0 starts with LPF disabled.
    #[arg(long, default_value_t = 120.0)]
    lpf_cutoff: f32,
}

fn parse_rated(s: &str) -> Result<[f32; 6], String> {
    let parts: Vec<f32> = s
        .split(',')
        .map(|p| p.trim().parse::<f32>().map_err(|e| e.to_string()))
        .collect::<Result<_, _>>()?;
    if parts.len() != 6 {
        return Err(format!("expected 6 values, got {}", parts.len()));
    }
    Ok([parts[0], parts[1], parts[2], parts[3], parts[4], parts[5]])
}

enum SensorEvent {
    Sample {
        raw: ForceTorqueRaw,
        received_at: Instant,
    },
    Notice(String),
    Error(String),
}

enum UiCommand {
    Tare,
    ClearTare,
    Restart,
    Quit,
}

struct App {
    args: Args,
    latest: Option<ForceTorqueRaw>,
    sample_count: u64,
    last_notice: Option<String>,
    last_error: Option<String>,
    rate_hz: f64,
    rate_window_count: u64,
    rate_window_start: Option<Instant>,

    // LPF state (first-order RC, dt-adaptive).
    lpf_enabled: bool,
    lpf_cutoff_hz: f32,
    filt: [f32; 6],
    filt_initialized: bool,
    last_sample_at: Option<Instant>,
}

impl App {
    fn new(args: Args) -> Self {
        let user_cutoff = args.lpf_cutoff;
        let lpf_enabled = user_cutoff > 0.0;
        let lpf_cutoff_hz = if user_cutoff > 0.0 {
            user_cutoff.clamp(LPF_MIN_HZ, LPF_MAX_HZ)
        } else {
            120.0
        };
        Self {
            args,
            latest: None,
            sample_count: 0,
            last_notice: None,
            last_error: None,
            rate_hz: 0.0,
            rate_window_count: 0,
            rate_window_start: None,
            lpf_enabled,
            lpf_cutoff_hz,
            filt: [0.0; 6],
            filt_initialized: false,
            last_sample_at: None,
        }
    }

    fn toggle_lpf(&mut self) {
        self.lpf_enabled = !self.lpf_enabled;
        // Re-seed the filter on next sample so toggling back on doesn't show
        // stale post-burst state for ~1/fc seconds.
        self.filt_initialized = false;
    }

    /// Step the cutoff up (`dir > 0`) or down (`dir < 0`). Step size depends
    /// on the current cutoff so 10→1200 covers in ~20 keystrokes either way.
    fn bump_cutoff(&mut self, dir: i32) {
        let step = if self.lpf_cutoff_hz < 100.0 {
            10.0
        } else if self.lpf_cutoff_hz < 500.0 {
            25.0
        } else {
            100.0
        };
        let next = self.lpf_cutoff_hz + dir as f32 * step;
        self.lpf_cutoff_hz = next.clamp(LPF_MIN_HZ, LPF_MAX_HZ);
        // Round to a clean grid for display niceness.
        if step >= 100.0 {
            self.lpf_cutoff_hz = (self.lpf_cutoff_hz / 100.0).round() * 100.0;
        } else if step >= 25.0 {
            self.lpf_cutoff_hz = (self.lpf_cutoff_hz / 25.0).round() * 25.0;
        } else {
            self.lpf_cutoff_hz = (self.lpf_cutoff_hz / 10.0).round() * 10.0;
        }
        self.lpf_cutoff_hz = self.lpf_cutoff_hz.clamp(LPF_MIN_HZ, LPF_MAX_HZ);
    }

    fn ingest(&mut self, ev: SensorEvent) {
        match ev {
            SensorEvent::Sample { raw, received_at } => {
                let counts = [
                    raw.force[0] as f32,
                    raw.force[1] as f32,
                    raw.force[2] as f32,
                    raw.moment[0] as f32,
                    raw.moment[1] as f32,
                    raw.moment[2] as f32,
                ];

                if !self.filt_initialized {
                    self.filt = counts;
                    self.filt_initialized = true;
                } else if self.lpf_enabled {
                    // dt-adaptive first-order RC: α = dt / (RC + dt), RC = 1/(2π·fc).
                    let dt = match self.last_sample_at {
                        Some(t) => received_at
                            .duration_since(t)
                            .as_secs_f32()
                            .max(1e-6),
                        None => 1.0e-3,
                    };
                    let rc = 1.0 / (2.0 * core::f32::consts::PI * self.lpf_cutoff_hz);
                    let alpha = dt / (rc + dt);
                    for i in 0..6 {
                        self.filt[i] += alpha * (counts[i] - self.filt[i]);
                    }
                } else {
                    self.filt = counts;
                }

                self.last_sample_at = Some(received_at);
                self.latest = Some(raw);
                self.sample_count += 1;

                // Rate tracking — anchored on sensor-thread timestamps.
                self.rate_window_count += 1;
                let win_start = *self.rate_window_start.get_or_insert(received_at);
                let win = received_at.duration_since(win_start);
                if win >= Duration::from_millis(500) {
                    self.rate_hz = self.rate_window_count as f64 / win.as_secs_f64();
                    self.rate_window_count = 0;
                    self.rate_window_start = Some(received_at);
                }

                self.last_error = None;
            }
            SensorEvent::Notice(s) => {
                // tare events change the signal baseline — re-seed the filter.
                if s == "tare applied" || s == "tare cleared" {
                    self.filt_initialized = false;
                }
                self.last_notice = Some(s);
            }
            SensorEvent::Error(s) => self.last_error = Some(s),
        }
    }
}

fn main() -> Result<()> {
    let args = Args::parse();

    let (ev_tx, ev_rx) = mpsc::channel::<SensorEvent>();
    let (cmd_tx, cmd_rx) = mpsc::channel::<UiCommand>();

    let sensor_args = args.clone();
    let sensor_handle = thread::spawn(move || run_sensor(sensor_args, ev_tx, cmd_rx));

    let mut terminal = ratatui::init();
    let mut app = App::new(args);
    let res = run_app(&mut terminal, &mut app, ev_rx, &cmd_tx);
    ratatui::restore();

    let _ = cmd_tx.send(UiCommand::Quit);
    let _ = sensor_handle.join();

    res
}

fn run_app(
    terminal: &mut DefaultTerminal,
    app: &mut App,
    ev_rx: Receiver<SensorEvent>,
    cmd_tx: &Sender<UiCommand>,
) -> Result<()> {
    let tick = Duration::from_millis(33); // ~30 FPS draw budget

    loop {
        loop {
            match ev_rx.try_recv() {
                Ok(ev) => app.ingest(ev),
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    app.last_error = Some("sensor thread terminated".into());
                    break;
                }
            }
        }

        let draw_start = Instant::now();
        terminal.draw(|f| ui(f, app))?;

        let timeout = tick.saturating_sub(draw_start.elapsed());
        if event::poll(timeout).context("event poll")? {
            if let Event::Key(key) = event::read()? {
                if key.kind != KeyEventKind::Press {
                    continue;
                }
                match key.code {
                    KeyCode::Char('q') | KeyCode::Esc => return Ok(()),
                    KeyCode::Char('z') => {
                        let _ = cmd_tx.send(UiCommand::Tare);
                    }
                    KeyCode::Char('c') => {
                        let _ = cmd_tx.send(UiCommand::ClearTare);
                    }
                    KeyCode::Char('r') => {
                        let _ = cmd_tx.send(UiCommand::Restart);
                    }
                    KeyCode::Char('l') => app.toggle_lpf(),
                    KeyCode::Char('+') | KeyCode::Char('=') => app.bump_cutoff(1),
                    KeyCode::Char('-') | KeyCode::Char('_') => app.bump_cutoff(-1),
                    _ => {}
                }
            }
        }
    }
}

fn run_sensor(args: Args, ev_tx: Sender<SensorEvent>, cmd_rx: Receiver<UiCommand>) {
    let mut sensor = match Leptrino::open(&args.device, args.baud, Duration::from_millis(100)) {
        Ok(s) => s,
        Err(e) => {
            let _ = ev_tx.send(SensorEvent::Error(format!("open failed: {}", e)));
            return;
        }
    };

    if let Err(e) = sensor.start_stream() {
        let _ = ev_tx.send(SensorEvent::Error(format!("start_stream failed: {}", e)));
        return;
    }
    let _ = ev_tx.send(SensorEvent::Notice("streaming".into()));

    loop {
        loop {
            match cmd_rx.try_recv() {
                Ok(UiCommand::Tare) => {
                    let msg = match sensor.tare() {
                        Ok(_) => SensorEvent::Notice("tare applied".into()),
                        Err(e) => SensorEvent::Error(format!("tare: {}", e)),
                    };
                    let _ = ev_tx.send(msg);
                }
                Ok(UiCommand::ClearTare) => {
                    sensor.clear_tare();
                    let _ = ev_tx.send(SensorEvent::Notice("tare cleared".into()));
                }
                Ok(UiCommand::Restart) => {
                    let _ = sensor.stop_stream();
                    let msg = match sensor.start_stream() {
                        Ok(_) => SensorEvent::Notice("restarted".into()),
                        Err(e) => SensorEvent::Error(format!("restart: {}", e)),
                    };
                    let _ = ev_tx.send(msg);
                }
                Ok(UiCommand::Quit) => {
                    let _ = sensor.stop_stream();
                    return;
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    let _ = sensor.stop_stream();
                    return;
                }
            }
        }

        match sensor.read_sample() {
            Ok(sample) => {
                let received_at = Instant::now();
                if ev_tx
                    .send(SensorEvent::Sample {
                        raw: sample,
                        received_at,
                    })
                    .is_err()
                {
                    let _ = sensor.stop_stream();
                    return;
                }
            }
            Err(leptrino::Error::Timeout(_)) => {}
            Err(e) => {
                let _ = ev_tx.send(SensorEvent::Error(format!("read: {}", e)));
                thread::sleep(Duration::from_millis(100));
            }
        }
    }
}

// ---------------- rendering ----------------

const LABELS: [&str; 6] = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"];
const UNITS: [&str; 6] = ["N", "N", "N", "Nm", "Nm", "Nm"];

fn ui(f: &mut Frame, app: &App) {
    let chunks = Layout::default()
        .direction(Direction::Vertical)
        .constraints([
            Constraint::Length(3), // header
            Constraint::Min(8),    // axes
            Constraint::Length(3), // footer
        ])
        .split(f.area());

    render_header(f, chunks[0], app);
    render_axes(f, chunks[1], app);
    render_footer(f, chunks[2], app);
}

fn render_header(f: &mut Frame, area: Rect, app: &App) {
    let status = match app.latest {
        Some(s) => format!("0x{:02X}", s.status),
        None => "—".into(),
    };
    let temp = match app.latest {
        Some(s) => format!("{}", s.temperature),
        None => "—".into(),
    };
    let lpf_value = format!("{:>4.0} Hz", app.lpf_cutoff_hz);
    let lpf_state = if app.lpf_enabled { "" } else { " (off)" };
    let lpf_style = if app.lpf_enabled {
        Style::default().fg(Color::Cyan).add_modifier(Modifier::BOLD)
    } else {
        Style::default().add_modifier(Modifier::DIM)
    };
    let dim = Style::default().add_modifier(Modifier::DIM);
    let lines = vec![Line::from(vec![
        Span::styled("device ", dim),
        Span::raw(app.args.device.clone()),
        Span::raw("  "),
        Span::styled("baud ", dim),
        Span::raw(app.args.baud.to_string()),
        Span::raw("  "),
        Span::styled("samples ", dim),
        Span::raw(app.sample_count.to_string()),
        Span::raw("  "),
        Span::styled("rate ", dim),
        Span::raw(format!("{:>6.1} Hz", app.rate_hz)),
        Span::raw("  "),
        Span::styled("lpf ", dim),
        Span::styled(lpf_value, lpf_style),
        Span::styled(lpf_state, Style::default().add_modifier(Modifier::DIM)),
        Span::raw("  "),
        Span::styled("temp ", dim),
        Span::raw(temp),
        Span::raw("  "),
        Span::styled("status ", dim),
        Span::raw(status),
    ])];
    let p = Paragraph::new(lines)
        .block(Block::default().borders(Borders::ALL).title("leptrino-tui"));
    f.render_widget(p, area);
}

fn render_axes(f: &mut Frame, area: Rect, app: &App) {
    let block = Block::default().borders(Borders::ALL).title("force / torque");
    let inner = block.inner(area);
    f.render_widget(block, area);

    if app.latest.is_none() {
        let p = Paragraph::new("waiting for first sample…")
            .style(Style::default().add_modifier(Modifier::DIM));
        f.render_widget(p, inner);
        return;
    }

    let rows = Layout::default()
        .direction(Direction::Vertical)
        .constraints([Constraint::Length(1); 6])
        .split(inner);

    // Filtered counts (or last raw, if LPF was just toggled off and we haven't
    // re-seeded yet — App::ingest keeps `filt` in sync with raw when disabled).
    let values: [f32; 6] = app.filt;

    for i in 0..6 {
        let cols = Layout::default()
            .direction(Direction::Horizontal)
            .constraints([
                Constraint::Length(4),  // label
                Constraint::Length(10), // raw count (filtered)
                Constraint::Length(16), // SI value
                Constraint::Min(12),    // gauge
            ])
            .split(rows[i]);

        f.render_widget(
            Paragraph::new(LABELS[i]).style(Style::default().add_modifier(Modifier::BOLD)),
            cols[0],
        );
        f.render_widget(Paragraph::new(format!("{:>8.0}", values[i])), cols[1]);

        let (si_str, pct) = if let Some(rated) = app.args.rated {
            if rated[i] > 0.0 {
                let v = values[i] / 10_000.0 * rated[i];
                (
                    format!("{:>10.3} {}", v, UNITS[i]),
                    (v.abs() / rated[i]).min(1.0) as f64,
                )
            } else {
                ("—".into(), 0.0)
            }
        } else {
            (
                "—".into(),
                (values[i].abs() / i16::MAX as f32).min(1.0) as f64,
            )
        };
        f.render_widget(Paragraph::new(si_str), cols[2]);

        let color = if pct < 0.25 {
            Color::Green
        } else if pct < 0.75 {
            Color::Yellow
        } else {
            Color::Red
        };
        let gauge = Gauge::default()
            .gauge_style(Style::default().fg(color))
            .ratio(pct)
            .label(format!("{:>5.1}%", pct * 100.0));
        f.render_widget(gauge, cols[3]);
    }
}

fn render_footer(f: &mut Frame, area: Rect, app: &App) {
    let lpf_label = if app.lpf_enabled {
        format!(" lpf:{:.0}Hz  ", app.lpf_cutoff_hz)
    } else {
        format!(" lpf:off({:.0}Hz)  ", app.lpf_cutoff_hz)
    };
    let cutoff_hint = format!(" cutoff [{:.0} Hz]  ", app.lpf_cutoff_hz);
    let mut spans: Vec<Span> = vec![
        key_chip("q"),
        Span::raw(" quit  "),
        key_chip("z"),
        Span::raw(" tare  "),
        key_chip("c"),
        Span::raw(" clear  "),
        key_chip("r"),
        Span::raw(" restart  "),
        key_chip("l"),
        Span::raw(lpf_label),
        key_chip("+/-"),
        Span::raw(cutoff_hint),
    ];
    if let Some(err) = &app.last_error {
        spans.push(Span::raw("  "));
        spans.push(Span::styled(
            format!("error: {}", err),
            Style::default().fg(Color::Red),
        ));
    } else if let Some(note) = &app.last_notice {
        spans.push(Span::raw("  "));
        spans.push(Span::styled(
            note.clone(),
            Style::default().fg(Color::Cyan),
        ));
    }
    let p = Paragraph::new(Line::from(spans)).block(Block::default().borders(Borders::ALL));
    f.render_widget(p, area);
}

fn key_chip(k: &str) -> Span<'_> {
    Span::styled(
        k,
        Style::default()
            .fg(Color::Yellow)
            .add_modifier(Modifier::BOLD),
    )
}
