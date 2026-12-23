use crate::brain::{self, Table};
use crate::control_law::{FULL_DUTY, WHEEL_ANGLES};
use crate::metrics::AxisMetrics;
use crate::robot_state::{RobotPose, wrap_angle};
use crate::table::{self, ATTACK_S, BLUE_STABLES, Trip, YELLOW_MOATS, Zone};
use crate::{
    AXES, COLUMNS, Grade, RunResult, SATURATION_PCT, Sample, SimConfig, axis_metrics, metric_cells,
    saturation_pct, simulate, verdict_text,
};
use eframe::egui::{
    self, Color32, ColorImage, DragValue, RichText, Slider, SliderClamping, TextureHandle,
    TextureOptions, Ui,
};
use egui_plot::{
    Arrows, HLine, Legend, Line, MarkerShape, Plot, PlotImage, PlotPoint, PlotPoints, PlotUi,
    Points, Polygon, VLine,
};
use std::f64::consts::TAU;
use std::ops::RangeInclusive;

// A full-duty command draws a 200 mm arrow
const COMMAND_ARROW_MM: f64 = 200.0 / FULL_DUTY as f64;
// The velocity arrow shows where the robot will be in 0.3 s
const VELOCITY_ARROW_S: f64 = 0.3;
// Arrow head size, in screen points
const ARROW_TIP: f32 = 14.0;
const WHEEL_COLORS: [Color32; 3] = [
    Color32::from_rgb(80, 160, 255),
    Color32::from_rgb(90, 210, 120),
    Color32::from_rgb(200, 130, 255),
];
const SATURATED: Color32 = Color32::from_rgb(255, 70, 70);
const TARGET: Color32 = Color32::from_rgb(255, 200, 60);
const PLANNED_PATH: Color32 = Color32::from_rgb(80, 160, 255);
const STONES: Color32 = Color32::from_rgb(190, 150, 100);
const BLUE_TEAM: Color32 = Color32::from_rgb(0, 110, 170);
const YELLOW_TEAM: Color32 = Color32::from_rgb(230, 170, 0);
const BLOCKED_TILE: Color32 = Color32::from_rgb(110, 25, 25);
// The costliest tile that isn't blocked. Cheaper ones fade to transparent
const COSTLY_TILE: Color32 = Color32::from_rgb(200, 110, 30);
// Clearance under this is worth a look
const CLEARANCE_MM: f32 = 20.0;
const PLAYBACK_SPEEDS: [f32; 4] = [0.25, 0.5, 1.0, 2.0];

pub fn run() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1600.0, 900.0]),
        ..Default::default()
    };
    eframe::run_native(
        "PAMI control sim",
        options,
        Box::new(move |_| Ok(Box::new(App::new(default_config(true))))),
    )
}

struct App {
    config: SimConfig,
    run: RunResult,
    metrics: [AxisMetrics; 3],
    trip: Trip,
    table: Table,
    grid_texture: Option<TextureHandle>,
    t: f32,
    playing: bool,
    speed: f32,
}

impl App {
    fn new(config: SimConfig) -> Self {
        let run = simulate(&config);
        Self {
            config,
            metrics: axis_metrics(&config, &run.samples),
            trip: table::analyze(&run, config.target),
            run,
            table: brain::table(),
            grid_texture: None,
            t: 0.0,
            playing: true,
            speed: 1.0,
        }
    }

    fn rerun(&mut self) {
        self.run = simulate(&self.config);
        self.metrics = axis_metrics(&self.config, &self.run.samples);
        self.trip = table::analyze(&self.run, self.config.target);
        self.t = 0.0;
        self.playing = true;
    }

    fn index(&self) -> usize {
        self.run.samples.partition_point(|s| s.t <= self.t).saturating_sub(1)
    }

    fn settings(&mut self, ui: &mut Ui) -> bool {
        let mut changed = mode(ui, &mut self.config);
        if self.config.is_on_table {
            changed |= run_settings(ui, &mut self.config);
            self.trip_table(ui);
            ui.add_space(10.0);
            ui.collapsing("Controller and robot", |ui| {
                changed |= controller_settings(ui, &mut self.config);
                changed |= robot_settings(ui, &mut self.config);
            });
        } else {
            changed |= controller_settings(ui, &mut self.config);
            changed |= robot_settings(ui, &mut self.config);
            changed |= run_settings(ui, &mut self.config);
        }
        let reset = egui::Button::new("⟲  Reset to defaults");
        if ui.add_sized([ui.available_width(), 26.0], reset).clicked() {
            self.config = default_config(self.config.is_on_table);
            changed = true;
        }
        if !self.config.is_on_table {
            ui.add_space(10.0);
            self.metrics_table(ui);
        }
        changed
    }

    fn metrics_table(&self, ui: &mut Ui) {
        let mut overall = Grade::Good;
        section_title(ui, "Performance");
        egui::Grid::new("metrics").striped(true).spacing([10.0, 6.0]).show(ui, |ui| {
            ui.strong("axis");
            for name in COLUMNS {
                ui.strong(name);
            }
            ui.strong("verdict");
            ui.end_row();
            for ((name, unit), m) in AXES.iter().zip(&self.metrics) {
                let (cells, verdict) = metric_cells(unit, m);
                ui.label(*name);
                for (text, grade) in cells {
                    ui.label(graded(text, grade));
                }
                ui.label(graded(verdict_text(verdict).into(), Some(verdict)));
                overall = overall.max(verdict);
                ui.end_row();
            }
        });
        let saturation = saturation_pct(&self.run.samples);
        ui.label(graded(
            format!("saturated {saturation:.0} % of ticks"),
            Some(Grade::of(saturation, SATURATION_PCT)),
        ));
        ui.label(graded(format!("verdict {}", verdict_text(overall)), Some(overall)).strong());
    }

    fn trip_table(&self, ui: &mut Ui) {
        let trip = &self.trip;
        let (arrival, arrival_grade) = match trip.arrival_s {
            Some(t) => (format!("{t:.2} s"), Grade::of(t, (ATTACK_S / 2.0, ATTACK_S))),
            None => ("never".to_string(), Grade::Bad),
        };
        // Grades go up with the value, and a small clearance is what's bad
        let clearance =
            |mm: f32| (format!("{mm:.0} mm"), Some(Grade::of(-mm, (-CLEARANCE_MM, 0.0))));
        let rows = [
            ("arrival", (arrival, Some(arrival_grade))),
            ("final error", (format!("{:.0} mm", trip.final_error_mm), None)),
            ("closest to a stone", clearance(trip.stone_clearance_mm)),
            ("closest to the border", clearance(trip.border_clearance_mm)),
            ("travel", (format!("{:.0} mm", trip.travel_mm), None)),
            ("top speed", (format!("{:.0} mm/s", trip.top_speed), None)),
            ("target changes", (trip.target_changes.to_string(), None)),
        ];
        section_title(ui, "Drive");
        egui::Grid::new("trip").striped(true).spacing([16.0, 6.0]).show(ui, |ui| {
            for (name, (value, grade)) in rows {
                ui.label(name);
                ui.label(graded(value, grade));
                ui.end_row();
            }
        });
    }

    fn playback(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            if ui.button(if self.playing { "Pause" } else { "Play" }).clicked() {
                if !self.playing && self.t >= self.config.duration {
                    self.t = 0.0;
                }
                self.playing = !self.playing;
            }
            for speed in PLAYBACK_SPEEDS {
                ui.selectable_value(&mut self.speed, speed, format!("{speed}x"));
            }
            let custom = DragValue::new(&mut self.speed).range(0.01..=10.0).speed(0.01).suffix("x");
            ui.add(custom).on_hover_text("Custom speed: drag or double-click to type");
        });
        // Leave room for the slider's value box
        ui.spacing_mut().slider_width = ui.available_width() - 80.0;
        let scrub = Slider::new(&mut self.t, 0.0..=self.config.duration).suffix(" s");
        if ui.add(scrub).dragged() {
            self.playing = false;
        }
    }

    fn draw_table(&self, plot: &mut PlotUi, grid: &TextureHandle) {
        let size = [2.0 * self.table.half_width, 2.0 * self.table.half_length];
        plot.image(PlotImage::new("grid", grid, PlotPoint::new(0.0, 0.0), size));
        let (x, y) = (self.table.half_width as f64, self.table.half_length as f64);
        let border = vec![[-x, -y], [x, -y], [x, y], [-x, y]];
        plot.polygon(outline("border", border, Color32::GRAY));
        for (zones, color) in [(&BLUE_STABLES[..], BLUE_TEAM), (&YELLOW_MOATS[..], YELLOW_TEAM)] {
            for zone in zones {
                plot.polygon(outline(zone.name, zone.corners().to_vec(), color));
            }
        }
        for stones in self.table.quarries {
            let (x, y) = (stones.x as f64, stones.y as f64);
            let (dx, dy) = (stones.half_width as f64, stones.half_length as f64);
            let corners =
                vec![[x - dx, y - dy], [x + dx, y - dy], [x + dx, y + dy], [x - dx, y + dy]];
            plot.polygon(outline("stones", corners, STONES).fill_color(STONES));
        }
    }

    // The Brain's latest path, from where the robot is
    fn draw_plan(&self, plot: &mut PlotUi, robot: [f64; 2]) {
        let latest = self.run.plans.partition_point(|plan| plan.t <= self.t);
        let Some(plan) = latest.checked_sub(1).map(|i| &self.run.plans[i]) else {
            return;
        };
        let points: Vec<_> = plan.points.iter().map(|p| [p.x as f64, p.y as f64]).collect();
        let line = [vec![robot], points.clone()].concat();
        plot.line(Line::new("planned path", line).color(PLANNED_PATH).width(2.0));
        plot.points(Points::new("planned path", points).radius(4.0).color(PLANNED_PATH));
    }

    fn top_view(&mut self, ui: &mut Ui) {
        let grid = self.grid_texture.get_or_insert_with(|| {
            ui.ctx().load_texture("grid", grid_image(&self.table), TextureOptions::NEAREST)
        });
        let grid = grid.clone();
        let robot_radius = self.table.robot_radius as f64;
        let trail_end = self.index();
        let samples = &self.run.samples;
        let s = &samples[trail_end];
        let (x, y, theta) = (s.pose.x as f64, s.pose.y as f64, s.pose.theta as f64);
        let target = self.config.target;
        let (tx, ty, ttheta) = (target.x as f64, target.y as f64, target.theta as f64);
        let at = |angle: f64| [x + robot_radius * angle.cos(), y + robot_radius * angle.sin()];
        let path = |samples: &[Sample]| -> PlotPoints<'_> {
            samples.iter().map(|s| [s.pose.x as f64, s.pose.y as f64]).collect()
        };
        Plot::new("top").data_aspect(1.0).x_axis_label("x (mm)").y_axis_label("y (mm)").show(
            ui,
            |plot| {
                if self.config.is_on_table {
                    self.draw_table(plot, &grid);
                    self.draw_plan(plot, [x, y]);
                } else {
                    let error = vec![[x, y], [tx, ty]];
                    plot.line(Line::new("error", error).color(Color32::from_gray(90)));
                }
                plot.line(Line::new("path", path(samples)).color(Color32::from_gray(70)));
                plot.line(Line::new("trail", path(&samples[..=trail_end])).color(Color32::WHITE));
                plot.points(
                    Points::new("target", vec![[tx, ty]])
                        .shape(MarkerShape::Cross)
                        .radius(8.0)
                        .color(TARGET),
                );
                let heading = [tx + robot_radius * ttheta.cos(), ty + robot_radius * ttheta.sin()];
                plot.arrows(
                    Arrows::new("target", vec![[tx, ty]], vec![heading])
                        .tip_length(ARROW_TIP)
                        .color(TARGET),
                );
                let circle = (0..=48).map(|i| at(i as f64 / 48.0 * TAU)).collect::<Vec<_>>();
                plot.line(Line::new("robot", circle).color(Color32::LIGHT_GRAY));
                plot.line(Line::new("robot", vec![[x, y], at(theta)]).color(Color32::LIGHT_GRAY));
                // Too small to read on the whole table
                if !self.config.is_on_table {
                    draw_wheels(plot, s, robot_radius);
                }
                let velocity = [
                    x + s.vel.vx as f64 * VELOCITY_ARROW_S,
                    y + s.vel.vy as f64 * VELOCITY_ARROW_S,
                ];
                plot.arrows(
                    Arrows::new("velocity", vec![[x, y]], vec![velocity])
                        .tip_length(ARROW_TIP)
                        .color(Color32::WHITE),
                );
            },
        );
    }

    fn time_plots(&self, ui: &mut Ui) {
        let target = self.config.target;
        let series = |f: &dyn Fn(&Sample) -> f32| -> PlotPoints<'_> {
            self.run.samples.iter().map(|s| [s.t as f64, f(s) as f64]).collect()
        };
        let cursor = VLine::new("t", self.t).color(Color32::GRAY);
        let group = egui::Id::unique("time");
        let height = ui.available_height() / 3.0 - ui.spacing().item_spacing.y;
        let plot = |id: &str, label: &str| {
            Plot::new(id)
                .height(height)
                .legend(Legend::default())
                .link_axis(group, [true, false])
                .link_cursor(group, [true, false])
                .y_axis_label(label.to_string())
        };
        if self.config.is_on_table {
            // Shows where the robot brakes for a corner of the path
            plot("speed", "speed (mm/s)").show(ui, |plot| {
                plot.line(Line::new("speed", series(&|s| s.vel.vx.hypot(s.vel.vy))));
                plot.line(Line::new(
                    "distance to the next point (mm)",
                    series(&distance_to_target),
                ));
                plot.vline(cursor.clone());
            });
        } else {
            plot("xy", "error (mm)").show(ui, |plot| {
                plot.line(Line::new("x", series(&|s| target.x - s.measured.x)));
                plot.line(Line::new("y", series(&|s| target.y - s.measured.y)));
                plot.vline(cursor.clone());
            });
        }
        plot("theta", "θ error (°)").show(ui, |plot| {
            plot.line(Line::new(
                "θ",
                series(&|s| wrap_angle(target.theta - s.measured.theta).to_degrees()),
            ));
            plot.vline(cursor.clone());
        });
        plot("commands", "wheel command").show(ui, |plot| {
            for (i, color) in WHEEL_COLORS.iter().enumerate() {
                plot.line(
                    Line::new(format!("wheel {i}"), series(&|s| s.commands[i] as f32))
                        .color(*color),
                );
            }
            let limit = FULL_DUTY as f64;
            plot.hline(HLine::new("saturation", limit).color(SATURATED));
            plot.hline(HLine::new("saturation", -limit).color(SATURATED));
            plot.vline(cursor);
        });
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let is_on_table = self.config.is_on_table;
        // One id per mode, so each keeps its own width
        egui::Panel::left(egui::Id::unique(("settings", is_on_table))).show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.add_space(6.0);
                if self.settings(ui) {
                    self.rerun();
                }
            });
        });
        if self.playing {
            self.t += ui.input(|i| i.stable_dt) * self.speed;
            if self.t >= self.config.duration {
                self.t = self.config.duration;
                self.playing = false;
            }
            ui.ctx().request_repaint();
        }
        let plots_width = if is_on_table { 300.0 } else { 420.0 };
        egui::Panel::right(egui::Id::unique(("time plots", is_on_table)))
            .default_size(plots_width)
            .show(ui, |ui| self.time_plots(ui));
        egui::CentralPanel::default().show(ui, |ui| {
            egui::Panel::bottom("playback").show(ui, |ui| self.playback(ui));
            self.top_view(ui);
        });
    }
}

fn default_config(is_on_table: bool) -> SimConfig {
    if is_on_table {
        SimConfig::table(BLUE_STABLES[1].center(), YELLOW_MOATS[2].center())
    } else {
        SimConfig::default()
    }
}

// Keeps the gains and the robot, so both modes test the same ones
fn mode(ui: &mut Ui, config: &mut SimConfig) -> bool {
    let mut is_on_table = config.is_on_table;
    ui.horizontal(|ui| {
        ui.selectable_value(&mut is_on_table, true, "Table and pathfinding");
        ui.selectable_value(&mut is_on_table, false, "Single target");
    });
    ui.add_space(6.0);
    let changed = is_on_table != config.is_on_table;
    if changed {
        *config =
            SimConfig { params: config.params, robot: config.robot, ..default_config(is_on_table) };
    }
    changed
}

fn controller_settings(ui: &mut Ui, c: &mut SimConfig) -> bool {
    let mut changed = false;
    section(ui, "Controller", |ui| {
        changed |= slider(ui, "Kp", "/s", &mut c.params.kp, 0.0..=100.0, true);
        changed |= slider(ui, "Ki", "/s²", &mut c.params.ki, 0.0..=100.0, true);
        changed |= slider(ui, "Kd", "", &mut c.params.kd, 0.0..=10.0, true);
        changed |=
            slider(ui, "Integral limit", "mm·s", &mut c.params.integral_limit, 0.0..=10000.0, true);
        changed |=
            slider(ui, "Wheel distance", "mm", &mut c.params.wheel_distance, 0.1..=200.0, true);
        changed |= slider(
            ui,
            "Max wheel speed",
            "mm/s",
            &mut c.params.max_wheel_speed,
            100.0..=5000.0,
            false,
        );
    });
    changed
}

fn robot_settings(ui: &mut Ui, c: &mut SimConfig) -> bool {
    let mut changed = false;
    section(ui, "Robot", |ui| {
        let r = &mut c.robot;
        changed |= slider(ui, "Battery", "V", &mut r.battery_v, 6.0..=8.4, false);
        changed |= slider(ui, "Motor speed at 6 V", "rpm", &mut r.motor_rpm, 50.0..=1000.0, false);
        changed |= slider(ui, "Winding resistance", "Ω", &mut r.resistance_ohm, 1.0..=20.0, true);
        changed |= slider(ui, "Breakaway duty", "0..1", &mut r.breakaway_duty, 0.0..=0.5, false);
        changed |= slider(ui, "Gear backlash", "mm", &mut r.backlash_mm, 0.0..=3.0, false);
        changed |= slider(ui, "Mass", "kg", &mut r.mass_kg, 0.3..=5.0, false);
        changed |= slider(ui, "Wheel grip", "µ", &mut r.grip, 0.1..=1.2, false);
        changed |=
            slider(ui, "Wheel distance", "mm", &mut r.wheel_distance_mm, 30.0..=150.0, false);
    });
    changed
}

fn run_settings(ui: &mut Ui, c: &mut SimConfig) -> bool {
    let mut changed = false;
    section(ui, "Run", |ui| {
        if c.is_on_table {
            changed |= zone(ui, "From", &BLUE_STABLES, &mut c.start);
            changed |= zone(ui, "To", &YELLOW_MOATS, &mut c.target);
        }
        changed |= pose(ui, "Start", &mut c.start);
        changed |= pose(ui, "Target", &mut c.target);
        changed |= slider(ui, "Duration", "s", &mut c.duration, 0.5..=20.0, false);
    });
    changed
}

fn zone(ui: &mut Ui, label: &str, zones: &[Zone], pose: &mut RobotPose) -> bool {
    ui.label(label);
    let changed = ui
        .horizontal(|ui| {
            zones.iter().fold(false, |changed, zone| {
                changed | ui.selectable_value(pose, zone.center(), zone.name).changed()
            })
        })
        .inner;
    ui.end_row();
    changed
}

fn draw_wheels(plot: &mut PlotUi, s: &Sample, robot_radius: f64) {
    let (x, y, theta) = (s.pose.x as f64, s.pose.y as f64, s.pose.theta as f64);
    for (i, wheel_angle) in WHEEL_ANGLES.iter().enumerate() {
        let phi = *wheel_angle as f64 + theta;
        let wheel = [x + robot_radius * phi.cos(), y + robot_radius * phi.sin()];
        let length = s.commands[i] as f64 * COMMAND_ARROW_MM;
        let tip = [wheel[0] - length * phi.sin(), wheel[1] + length * phi.cos()];
        let color =
            if s.commands[i].unsigned_abs() >= FULL_DUTY { SATURATED } else { WHEEL_COLORS[i] };
        let name = format!("wheel {i}");
        plot.points(Points::new(name.clone(), vec![wheel]).radius(5.0).color(WHEEL_COLORS[i]));
        plot.arrows(Arrows::new(name, vec![wheel], vec![tip]).tip_length(ARROW_TIP).color(color));
    }
}

fn distance_to_target(s: &Sample) -> f32 {
    (s.target.x - s.pose.x).hypot(s.target.y - s.pose.y)
}

fn outline(name: &str, corners: Vec<[f64; 2]>, color: Color32) -> Polygon<'_> {
    Polygon::new(name, corners).stroke((2.0, color)).fill_color(Color32::TRANSPARENT)
}

// One pixel per tile
fn grid_image(table: &Table) -> ColorImage {
    let free_costs = table.costs.iter().filter(|cost| **cost != table.blocked);
    let highest = free_costs.max().copied().unwrap_or(0).max(1) as f32;
    let mut image = ColorImage::filled([table.lines, table.columns], Color32::TRANSPARENT);
    for (i, &cost) in table.costs.iter().enumerate() {
        let (line, column) = (i / table.columns, i % table.columns);
        // Images start at the top, the table's y at the bottom
        image[(line, table.columns - 1 - column)] = if cost == table.blocked {
            BLOCKED_TILE
        } else {
            COSTLY_TILE.gamma_multiply(cost as f32 / highest)
        };
    }
    image
}

fn section_title(ui: &mut Ui, title: &str) {
    ui.label(RichText::new(title).size(15.0).strong());
}

fn section(ui: &mut Ui, title: &str, add_rows: impl FnOnce(&mut Ui)) {
    egui::Frame::group(ui.style()).inner_margin(10.0).show(ui, |ui| {
        ui.set_width(ui.available_width());
        section_title(ui, title);
        ui.spacing_mut().slider_width = 200.0;
        egui::Grid::new(title).num_columns(2).spacing([16.0, 8.0]).show(ui, add_rows);
    });
    ui.add_space(6.0);
}

fn slider<Num: egui::emath::Numeric>(
    ui: &mut Ui, label: &str, unit: &str, value: &mut Num, range: RangeInclusive<Num>, log: bool,
) -> bool {
    ui.horizontal(|ui| {
        ui.label(label);
        ui.weak(unit);
    });
    // Never clamp, so a CLI value outside the range is kept as is
    let slider = Slider::new(value, range).logarithmic(log).clamping(SliderClamping::Never);
    let changed = ui.add(slider).changed();
    ui.end_row();
    changed
}

// θ is edited in degrees, stored in radians
fn pose(ui: &mut Ui, label: &str, pose: &mut RobotPose) -> bool {
    ui.label(label);
    let changed = ui
        .horizontal(|ui| {
            let mut degrees = pose.theta.to_degrees();
            // Non-short-circuit `|` so every widget is drawn
            let changed = ui.add(DragValue::new(&mut pose.x).suffix(" mm")).changed()
                | ui.add(DragValue::new(&mut pose.y).suffix(" mm")).changed()
                | ui.add(DragValue::new(&mut degrees).suffix("°")).changed();
            if changed {
                pose.theta = degrees.to_radians();
            }
            changed
        })
        .inner;
    ui.end_row();
    changed
}

fn graded(text: String, grade: Option<Grade>) -> RichText {
    let text = RichText::new(text);
    match grade {
        Some(Grade::Good) => text.color(Color32::from_rgb(90, 210, 120)),
        Some(Grade::Warn) => text.color(Color32::from_rgb(240, 200, 60)),
        Some(Grade::Bad) => text.color(SATURATED),
        None => text,
    }
}
