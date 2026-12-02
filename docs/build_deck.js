// Build MentorPi SMC project deck:  node docs/build_deck.js  (from repo root)
const path = require("path");
const pptxgen = require("pptxgenjs");
const { imageSize } = (() => { try { return require("image-size"); } catch (e) { return {}; } })();
const { applyTheme } = require(process.env.PPTX_SKILL + "/scripts/apply_theme.js");
const fs = require("fs");

const FIG = path.join(__dirname, "figs");
const OUT = path.join(__dirname, "MentorPi_SMC_Project.pptx");

const THEME = {
  name: "MentorPi SMC",
  headFontFace: "Cambria",
  bodyFontFace: "Calibri",
  colors: {
    dk1: "14213D", lt1: "FFFFFF", dk2: "3B4A66", lt2: "F6F4EF",
    accent1: "E07A1F", accent2: "2B6CB0", accent3: "2F855A", accent4: "8A93A6",
    accent5: "C53030", accent6: "6B46C1", hlink: "2B6CB0", folHlink: "6B46C1",
  },
};
const HX = THEME.colors;
const BG_DARK = HX.dk1, BG_LIGHT = HX.lt2;

const pres = new pptxgen();
pres.layout = "LAYOUT_WIDE"; // 13.333 x 7.5
pres.title = "Sliding Mode Control on the Hiwonder MentorPi";
pres.author = "Anish";
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };
const C = pres.SchemeColor;
const W = 13.333, M = 0.6, CW = W - 2 * M;

// ---------- layouts ----------
pres.defineSlideMaster({
  title: "TITLE_DARK",
  background: { color: BG_DARK },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: M, y: 2.2, w: 11.5, h: 1.8, fontSize: 44, bold: true, color: C.background1, valign: "bottom", align: "left", margin: 0 }, text: "" } },
    { placeholder: { options: { name: "body", type: "body", x: M, y: 4.2, w: 11.5, h: 1.2, fontSize: 20, color: C.accent1, valign: "top", margin: 0 }, text: "" } },
  ],
});
pres.defineSlideMaster({
  title: "SECTION",
  background: { color: BG_DARK },
  objects: [
    { placeholder: { options: { name: "body", type: "body", x: M, y: 2.3, w: 4, h: 1.0, fontSize: 60, bold: true, color: C.accent1, margin: 0 }, text: "" } },
    { placeholder: { options: { name: "title", type: "title", x: M, y: 3.3, w: 11.5, h: 1.1, fontSize: 40, bold: true, color: C.background1, valign: "top", align: "left", margin: 0 }, text: "" } },
  ],
  slideNumber: { x: 12.3, y: 6.95, w: 0.6, h: 0.3, fontSize: 11, color: C.accent4, align: "right" },
});
pres.defineSlideMaster({
  title: "CONTENT",
  background: { color: BG_LIGHT },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: M, y: 0.32, w: CW, h: 0.8, fontSize: 30, bold: true, color: C.text1, valign: "middle", align: "left", margin: 0 }, text: "" } },
    { text: { text: "MentorPi · Sliding Mode Control", options: { x: M, y: 6.95, w: 5, h: 0.3, fontSize: 11, color: C.accent4, margin: 0 } } },
  ],
  slideNumber: { x: 12.3, y: 6.95, w: 0.6, h: 0.3, fontSize: 11, color: C.accent4, align: "right" },
});

// ---------- helpers ----------
let section = "";
const notesOf = (s, n) => { if (n) s.addNotes(n); };
function sec(title) { section = title; pres.addSection({ title }); }
function content(title, notes) {
  const s = pres.addSlide({ masterName: "CONTENT", sectionTitle: section });
  s.addText(title, { placeholder: "title" });
  notesOf(s, notes);
  return s;
}
function divider(num, title, notes) {
  const s = pres.addSlide({ masterName: "SECTION", sectionTitle: section });
  s.addText(num, { placeholder: "body" });
  s.addText(title, { placeholder: "title" });
  notesOf(s, notes);
  return s;
}
function pngSize(file) {
  const b = fs.readFileSync(file);
  return { w: b.readUInt32BE(16), h: b.readUInt32BE(20) };
}
// image fitted (contain) inside box, centred
function img(s, name, x, y, w, h, alt) {
  const f = path.join(FIG, name), d = pngSize(f), r = d.w / d.h;
  let iw = w, ih = w / r;
  if (ih > h) { ih = h; iw = h * r; }
  s.addImage({ path: f, x: x + (w - iw) / 2, y: y + (h - ih) / 2, w: iw, h: ih, altText: alt || name });
}
function shadow() { return { type: "outer", color: "000000", opacity: 0.12, blur: 6, offset: 2, angle: 90 }; }
function card(s, x, y, w, h, head, body, accent, opt = {}) {
  s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y, w, h, rectRadius: 0.08, fill: { color: C.background1 }, line: { color: C.background1 }, shadow: shadow(), objectName: "card " + head });
  const hs = opt.headSize || 18, bs = opt.bodySize || 16;
  s.addText(head, { x: x + 0.2, y: y + 0.12, w: w - 0.4, h: 0.45, fontSize: hs, bold: true, color: accent || C.accent2, margin: 0, isTextBox: true, valign: "top" });
  if (body) {
    const runs = Array.isArray(body) && typeof body[0] === "object"
      ? body
      : Array.isArray(body)
      ? body.map((t, i) => ({ text: t, options: { bullet: { indent: 14 }, breakLine: i < body.length - 1, paraSpaceAfter: 4 } }))
      : body;
    s.addText(runs, { x: x + 0.2, y: y + 0.6, w: w - 0.4, h: h - 0.72, fontSize: bs, color: C.text1, margin: 0, valign: "top", isTextBox: true, fontFace: opt.mono ? "Courier New" : undefined });
  }
}
function bullets(s, items, x, y, w, h, size = 16) {
  const runs = items.map((t, i) => {
    const o = { bullet: { indent: 16 }, breakLine: i < items.length - 1, paraSpaceAfter: 7 };
    if (Array.isArray(t)) return [{ text: t[0], options: { ...o, bold: true, breakLine: false } }, { text: t[1], options: { breakLine: i < items.length - 1 } }];
    return [{ text: t, options: o }];
  }).flat();
  s.addText(runs, { x, y, w, h, fontSize: size, color: C.text1, valign: "top", margin: 0, isTextBox: true });
}
function stat(s, x, y, w, big, label, color) {
  s.addText(big, { x, y, w, h: 0.85, fontSize: 40, bold: true, color: color || C.accent1, margin: 0, isTextBox: true, fontFace: "Cambria" });
  s.addText(label, { x, y: y + 0.85, w, h: 0.6, fontSize: 14, color: C.text2, margin: 0, isTextBox: true, valign: "top" });
}
function table(s, rows, x, y, w, colW, opt = {}) {
  const fs_ = opt.fontSize || 13;
  const data = rows.map((r, i) => r.map((c) => ({
    text: String(c),
    options: i === 0
      ? { bold: true, color: C.background1, fill: { color: C.text1 }, fontSize: fs_ }
      : { color: C.text1, fill: { color: i % 2 ? C.background1 : "EEEBE3" }, fontSize: fs_ },
  })));
  s.addTable(data, { x, y, w, colW, rowH: opt.rowH || 0.5, border: { type: "solid", pt: 0.5, color: "D9D4C7" }, margin: [3, 6, 3, 6], valign: "middle", autoPage: false });
}
function box(s, x, y, w, h, text, fill, color, size = 14, bold = true) {
  s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y, w, h, rectRadius: 0.06, fill: { color: fill }, line: { color: fill }, objectName: "box " + text.slice(0, 20) });
  s.addText(text, { x, y, w, h, fontSize: size, bold, color, align: "center", valign: "middle", margin: 2, isTextBox: true });
}
function arrow(s, x1, y1, x2, y2, color) {
  s.addShape(pres.shapes.LINE, { x: Math.min(x1, x2), y: Math.min(y1, y2), w: Math.abs(x2 - x1) || 0.001, h: Math.abs(y2 - y1) || 0.001, flipH: x2 < x1, flipV: y2 < y1, line: { color: color || HX.dk2, width: 1.75, endArrowType: "triangle" } });
}
function caption(s, text, x, y, w) {
  s.addText(text, { x, y, w, h: 0.35, fontSize: 12, italic: true, color: C.text2, margin: 0, isTextBox: true });
}
const CHART_TXT = { catAxisLabelColor: HX.dk2, valAxisLabelColor: HX.dk2, catAxisLabelFontFace: "+mn-lt", valAxisLabelFontFace: "+mn-lt", titleFontFace: "+mn-lt", legendFontFace: "+mn-lt", dataLabelFontFace: "+mn-lt", catAxisLabelFontSize: 12, valAxisLabelFontSize: 12, legendFontSize: 13, titleFontSize: 15, titleColor: HX.dk1, valGridLine: { color: "DDD8CC", size: 0.5 }, catGridLine: { style: "none" } };

// =====================================================================
sec("Introduction");
{
  const s = pres.addSlide({ masterName: "TITLE_DARK", sectionTitle: section });
  s.addText("Sliding Mode Control on a Real Mobile Robot", { placeholder: "title" });
  s.addText("Hiwonder MentorPi · ROS 2 Humble · Cartographer · SMC / ISMC / PID / FBL · A* recovery navigation", { placeholder: "body" });
  s.addText("Anish · December 2026", { x: M, y: 6.4, w: 6, h: 0.4, fontSize: 16, color: C.accent4, margin: 0, isTextBox: true });
  s.addNotes("Project overview: everything from bring-up to SMC tracking, controller comparison and navigation on real hardware.");
}
{
  const s = content("What we built, layer by layer", "Walk through the stack bottom-up; each layer has its own section later.");
  const items = [
    ["1", "Robot bring-up", "Docker ROS 2, motor-board fix, DDS domain 91, encrypted code folder", C.accent4],
    ["2", "Localization", "Cartographer map lab1 + lidar/IMU pose, click-to-localize", C.accent2],
    ["3", "System model", "Step tests → delay, lag, gain, skid; model replay 3.1 cm vs real 3.4 cm", C.accent3],
    ["4", "Controllers", "Kinematic SMC, ISMC, PID, FBL (CTC analogue), Kanayama", C.accent1],
    ["5", "Navigation", "Progress governor, A* rejoin, CBF safety filter, watchdogs", C.accent5],
    ["6", "Applications", "Figure-8 tracking, push/obstacle recovery, writing ANISH on the floor", C.accent6],
  ];
  items.forEach((it, i) => {
    const col = i % 3, row = Math.floor(i / 3);
    const x = M + col * 4.1, y = 1.45 + row * 2.6;
    s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y, w: 3.85, h: 2.3, rectRadius: 0.08, fill: { color: C.background1 }, line: { color: C.background1 }, shadow: shadow(), objectName: "layer " + it[1] });
    s.addShape(pres.shapes.OVAL, { x: x + 0.25, y: y + 0.25, w: 0.6, h: 0.6, fill: { color: it[3] }, line: { color: it[3] }, objectName: "num " + it[0] });
    s.addText(it[0], { x: x + 0.25, y: y + 0.25, w: 0.6, h: 0.6, fontSize: 20, bold: true, color: C.background1, align: "center", valign: "middle", margin: 0, isTextBox: true });
    s.addText(it[1], { x: x + 1.0, y: y + 0.25, w: 2.7, h: 0.6, fontSize: 19, bold: true, color: C.text1, valign: "middle", margin: 0, isTextBox: true });
    s.addText(it[2], { x: x + 0.25, y: y + 1.0, w: 3.35, h: 1.15, fontSize: 15, color: C.text2, valign: "top", margin: 0, isTextBox: true });
  });
}

// =====================================================================
sec("System");
divider("01", "System & setup", "Hardware, software stack and how the robot is brought up.");
{
  const s = content("Hardware and who does what", "All real-time control runs on the robot. The laptop only displays, commands and stores logs.");
  card(s, M, 1.4, 5.9, 5.3, "Robot · Raspberry Pi 5 (runs everything)", [
    "Hiwonder MentorPi, mecanum wheels, JGA27 310R 400 rpm motors",
    "STM32 'RRC Lite' motor board over /dev/ttyACM0 — no wheel encoder feedback",
    "MS200 2D lidar (USB), IMU on motor board",
    "ROS 2 Humble inside Docker container 'MentorPi'",
    "Our code: Cartographer, controllers, navigation — 20 Hz control loop",
    "Robot hotspot, IP 192.168.149.1",
  ], C.accent1, { bodySize: 17 });
  card(s, M + 6.2, 1.4, 5.9, 5.3, "Laptop (operator station)", [
    "RViz: map, robot, reference (green), driven path (red), A* route (orange), obstacles (magenta)",
    "DS4 joystick teleop with deadman (L1/L2) and Circle = e-stop",
    "Shell scripts send all commands over SSH (mp.sh, carto.sh, smc.sh)",
    "Pulls run CSVs, plots, metrics, model fitting",
    "Same ROS domain 91, FastDDS",
  ], C.accent2, { bodySize: 17 });
}
{
  const s = content("Software stack on the robot", "Each layer only talks to the one below through ROS topics. Layer colors match the section colors.");
  const L = [
    ["Applications", "figure-8 · push / obstacle recovery · text writing (ANISH)", HX.accent6],
    ["Navigation  (smc_nav)", "progress governor · TRACK/REJOIN state machine · A* rejoin · CBF filter · watchdogs", HX.accent5],
    ["Controllers", "SMC · ISMC · PID · FBL · Kanayama  +  feed-forward, deadband, skid & delay compensation", HX.accent1],
    ["State estimation", "Cartographer 2D (lidar + IMU) on saved map · pose averaging · delay predictor", HX.accent2],
    ["Hardware bring-up", "ros_robot_controller (patched) · lidar driver · IMU · /controller/cmd_vel", HX.accent4],
    ["Platform", "Raspberry Pi 5 · Docker 'MentorPi' · ROS 2 Humble · FastDDS domain 91 · gocryptfs vault", HX.dk2],
  ];
  L.forEach((l, i) => {
    const y = 1.35 + i * 0.9;
    box(s, M, y, 3.4, 0.75, l[0], l[2], HX.lt1, 16);
    s.addText(l[1], { x: M + 3.6, y, w: 8.5, h: 0.75, fontSize: 15, color: C.text1, valign: "middle", margin: 0, isTextBox: true });
  });
}
{
  const s = content("Robot setup: what has to start, in order", "Step 2 starts hardware bring-up automatically if it is not running. Every terminal's Ctrl-C stops its own process on the robot.");
  const steps = [
    ["Power on", "Robot on, lidar plugged into Pi. Laptop joins robot hotspot. Docker container 'MentorPi' starts by itself"],
    ["Unlock code", "./mp.sh unlock → gocryptfs mounts ~/anish inside the container (needed after every power-off)"],
    ["Hardware", "Hiwonder robot.launch.py: motor board driver, IMU, lidar, odom. Factory app bring-up and joystick_control are stopped first"],
    ["Localize", "./carto.sh localize lab1 → Cartographer on saved map; in RViz set 2D Pose Estimate until lidar sits on walls"],
    ["Teleop", "./joy_teleop.py → DS4 on laptop; release deadman before autonomous motion"],
    ["Controller", "./smc.sh nav controller:=smc|ismc|pid|fbl  then  ./smc.sh navgo; afterwards ./smc.sh plot"],
  ];
  steps.forEach((st, i) => {
    const y = 1.35 + i * 0.9;
    s.addShape(pres.shapes.OVAL, { x: M, y: y + 0.08, w: 0.6, h: 0.6, fill: { color: C.accent1 }, line: { color: C.accent1 }, objectName: "step " + (i + 1) });
    s.addText(String(i + 1), { x: M, y: y + 0.08, w: 0.6, h: 0.6, fontSize: 18, bold: true, color: C.background1, align: "center", valign: "middle", margin: 0, isTextBox: true });
    s.addText(st[0], { x: M + 0.85, y, w: 2.2, h: 0.75, fontSize: 17, bold: true, color: C.text1, valign: "middle", margin: 0, isTextBox: true });
    s.addText(st[1], { x: M + 3.1, y, w: 9.0, h: 0.75, fontSize: 15, color: C.text2, valign: "middle", margin: 0, isTextBox: true });
  });
}

// =====================================================================
sec("Problems faced");
divider("02", "Problems we hit and how we fixed them", "Most of the time went into making the platform reliable before any control work.");
{
  const s = content("Platform problems", "These were all real failures on the robot; each fix is now built into the scripts.");
  table(s, [
    ["Symptom", "Root cause", "Fix"],
    ["Wheels run away, ignore stop, beeping", "Driver sends motor type / battery level → board positive-feedback loop", "Patched driver to skip both; power-cycle clears board RAM"],
    ["Laptop sees no robot topics", "Laptop .bashrc: Cyclone DDS, domain 11, localhost-only", "env.sh + scripts force FastDDS, domain 91"],
    ["Motors stop mid-run", "Battery cut-off ≈ 7.2 V (beeps at 6.9 V)", "battery_ok check before runs (min 7.2 V)"],
    ["Pi at 100 % CPU", "Hiwonder joystick_control busy-loop", "Killed at hardware bring-up"],
    ["Lidar disappears", "USB re-enumerates ttyUSB0 → ttyUSB1", "mp.sh lidar restarts driver with same args"],
    ["SSH commands hang", "zsh .robotrc, held sessions, stop script killed own shell", "bash light env, ssh -n, detached build, single stop call"],
    ["Board ignores commands, keeps last speed", "Hiwonder wifi.service also opens ttyACM0", "Identified; left untouched (shared robot)"],
  ], M, 1.35, CW, [3.4, 4.5, 4.23], { fontSize: 15, rowH: 0.6 });
}
{
  const s = content("Software and control problems", "The zsh glob bug is why one FBL run was invalid: three navigation nodes were driving at once.");
  table(s, [
    ["Symptom", "Root cause", "Fix"],
    ["Three controllers driving at once", "zsh glob ate unquoted '[n]av.launch.py' → stop never ran", "Quoted patterns + auto-unload before load"],
    ["Robot turned 90° after Pose Estimate", "Cartographer tracking frame is imu_link (rotated −90°)", "initpose node converts base pose → tracking frame"],
    ["Zig-zag 13.8 cm error (run 1)", "Mecanum strafe slips: gain 0.58, ±40° drift", "Drive as differential robot (no strafe)"],
    ["Pose sawtooth at 10 Hz, lag", "Cartographer update rate + 0.2 s delay", "Pose averaging + delay predictor"],
    ["Robot ran 35 % too fast", "Governor dragged target along with robot", "Target may fall ≤ 10 cm behind"],
    ["False 'pushed' trigger, loops back", "Wobble crossed threshold; rejoin to old checkpoint", "Debounce 0.15 m for 0.3 s; rejoin forward"],
    ["Watchdog false trips", "Frame-diff speed noise; turning counted as 'still'", "0.5 s window; still = v≈0 and ω≈0"],
    ["ISMC chatter on real robot", "Real pose noise ≫ simulated", "Wider boundary layer (planned)"],
  ], M, 1.35, CW, [3.4, 4.5, 4.23], { fontSize: 15, rowH: 0.6 });
}
{
  const s = content("Deep dive: the wheel runaway", "We reproduced it: sending motor type 0 in a test brought the runaway back until the next power cycle.");
  stat(s, M, 1.5, 3.6, "0x02", "motor-type command sent by the stock driver at every start", C.accent5);
  stat(s, M, 3.2, 3.6, "RAM", "setting persists in the board until power-off — restart of ROS does not help", C.accent5);
  stat(s, M, 4.9, 3.6, "0", "runaways since the driver patch (only power-cycle resets)", C.accent3);
  card(s, M + 4.2, 1.45, 7.9, 5.2, "What happened and the fix", [
    "Symptom: zero command → wheel keeps accelerating; robot 'resists' when held; constant beeping",
    "Firmware treats a wrong motor type as wrong encoder polarity → speed loop becomes positive feedback",
    "Patched ros_robot_controller_node.py: skip set_motor_type and set_battery_level (env flags RRC_SEND_MOTOR_TYPE / RRC_SEND_BATTERY_LEVEL, backups kept)",
    "Hiwonder wifi.py can also open the serial port and send motor type when its ROS check times out — likely cause of the later 'keeps last speed' event",
    "Rule: never send motor type / battery level; if it ever runs away, power-cycle",
  ], C.accent5, { bodySize: 17 });
}

// =====================================================================
sec("Localization and model");
divider("03", "Localization and system identification", "No wheel encoders, so all feedback is the Cartographer pose.");
{
  const s = content("Mapping the lab with Cartographer", "Map built by joystick-driving a loop; saved as pbstream so localization can freeze it.");
  img(s, "map_lab1.png", M, 1.3, 3.6, 5.45, "Occupancy map lab1");
  card(s, M + 4.0, 1.4, 8.1, 5.3, "Cartographer 2D: lidar + IMU", [
    "Map 'lab1' ≈ 12 × 20 m, 5 cm cells, saved as .pgm/.yaml + .pbstream",
    "Tracking frame imu_link (mounted rotated −90°); IMU for heading, lidar for scan matching",
    "Odometry = integrated commands only (no encoders) → not trusted; Cartographer is the fusion",
    "Localization mode: load pbstream, pure_localization_trimmer keeps 3 submaps",
    "Click-to-localize: RViz 2D Pose Estimate → initpose node finishes the trajectory and starts a new one at the clicked pose",
    "Hiwonder EKF switched off to avoid conflicting TF",
  ], C.accent2, { bodySize: 17 });
}
{
  const s = content("Making the pose usable for control", "Delay compensation was the single biggest improvement in the diff-drive runs.");
  const xs = [M, M + 3.1, M + 6.2, M + 9.3];
  const lab = ["Cartographer pose\n~10 Hz, 0.2 s late", "Pose averaging\n0.1 s window", "Delay predictor\nroll forward with last commands", "Controller\n20 Hz"];
  const col = [HX.accent2, HX.dk2, HX.dk2, HX.accent1];
  xs.forEach((x, i) => { box(s, x, 1.6, 2.7, 1.2, lab[i], col[i], HX.lt1, 15); if (i < 3) arrow(s, x + 2.72, 2.2, x + 3.08, 2.2); });
  card(s, M, 3.3, 5.9, 3.35, "Why it was needed", [
    "Pose arrives in 10 Hz steps → sawtooth error, controller chases jumps",
    "0.2 s of latency at 0.15 m/s = 3 cm of position error before control acts",
    "No encoders: nothing faster to fuse",
  ], C.accent5, { bodySize: 17 });
  card(s, M + 6.2, 3.3, 5.9, 3.35, "What each block does", [
    "Averaging removes the step pattern without much lag",
    "Predictor integrates the commands sent in the last 0.16 s (identified delay)",
    "Skid term: v_y = −0.17 · v · ω added to the prediction",
  ], C.accent3, { bodySize: 17 });
}
{
  const s = content("System identification: step tests on the floor", "Strafe gain 0.56–0.61 at 0.1 m/s and up to 42° direction error is why strafe was dropped.");
  s.addChart(pres.charts.BAR, [{ name: "speed gain", labels: ["rot +", "rot −", "fwd .10", "back .10", "left .10", "right .10", "fwd .20", "back .20", "left .20", "right .20"], values: [.99, .87, .84, .91, .61, .56, .92, .81, .84, .79] }], {
    x: M, y: 1.3, w: 7.2, h: 4.4, barDir: "col", chartColors: [HX.accent2], showValue: true, dataLabelPosition: "outEnd", dataLabelFormatCode: "0.00", dataLabelColor: HX.dk1, dataLabelFontSize: 11,
    showTitle: true, title: "Actual / commanded speed", showLegend: false, valAxisMinVal: 0, valAxisMaxVal: 1.1, ...CHART_TXT,
  });
  s.addChart(pres.charts.BAR, [{ name: "direction error", labels: ["fwd .10", "back .10", "left .10", "right .10", "fwd .20", "back .20", "left .20", "right .20"], values: [1, 1, 42, 33, 0, 1, 19, 8] }], {
    x: M + 7.4, y: 1.3, w: 4.7, h: 4.4, barDir: "col", chartColors: [HX.accent5], showValue: true, dataLabelPosition: "outEnd", dataLabelColor: HX.dk1, dataLabelFontSize: 11,
    showTitle: true, title: "Direction error [deg]", showLegend: false, valAxisMinVal: 0, ...CHART_TXT,
  });
  bullets(s, [["Forward ", "gain ≈ 0.87, deadband ≈ 0.045 m/s, response ≈ 0.55 s"], ["Strafe ", "slips and drifts diagonally → robot is driven as differential drive"]], M, 5.85, CW, 1.0, 15);
}
{
  const s = content("Closed-loop model fitted from run 3", "Model replay error 3.1 cm vs real 3.4 cm, so the simulator is close enough for tuning.");
  const st = [["0.16 s", "speed delay"], ["0.05 s", "speed lag τ"], ["0.87", "speed gain"], ["0.08 s", "turn delay"], ["0.25 s", "turn lag τ"], ["0.95", "turn gain (R² 0.94)"]];
  st.forEach((v, i) => stat(s, M + (i % 3) * 2.4, 1.45 + Math.floor(i / 3) * 1.8, 2.3, v[0], v[1], i < 3 ? C.accent2 : C.accent1));
  card(s, M + 7.4, 1.45, 4.7, 5.2, "Model used in simulation", [
    "First-order lag + dead time per channel",
    "Skid: v_y = −0.17 · v · ω",
    "Replay of run 3 commands: 3.1 cm RMSE vs 3.4 cm on robot",
    "Used to tune SMC/ISMC/FBL/PID and to test disturbances safely",
  ], C.accent3, { bodySize: 17 });
  s.addText("Every channel: u_actual(t) = gain · lag( u_cmd(t − delay) )", { x: M, y: 5.3, w: 6.9, h: 0.6, fontSize: 14, fontFace: "Courier New", color: C.text1, margin: 0, isTextBox: true });
}

// =====================================================================
sec("Sliding mode control");
divider("04", "Sliding mode control", "From the failed mecanum version to the 3.4 cm differential-drive tracker.");
{
  const s = content("First attempt vs fixed design", "Same figure-8 reference. Run 1 used holonomic SMC with strafe; run 3 the kinematic diff-drive SMC.");
  img(s, "run1_vs_run3.png", M, 1.25, CW, 4.9, "Run 1 vs run 3 trajectories");
  caption(s, "Dashed = reference, solid = Cartographer pose. Figure-8 1.0 m, 60 s per lap.", M, 6.3, CW);
}
{
  const s = content("The diff-drive SMC law (Yang & Kim 1999)", "Sat() instead of sign() gives a boundary layer φ, trading a little accuracy for no chattering.");
  card(s, M, 1.35, 5.9, 2.4, "1 · Errors in the robot frame", [
    { text: "e_x =  cosθ·(x_d−x) + sinθ·(y_d−y)", options: { breakLine: true } },
    { text: "e_y = −sinθ·(x_d−x) + cosθ·(y_d−y)", options: { breakLine: true } },
    { text: "e_θ = θ_d − θ", options: {} },
  ], C.accent2, { mono: true, bodySize: 16 });
  card(s, M + 6.2, 1.35, 5.9, 2.4, "2 · Sliding surfaces", [
    { text: "s1 = e_x  (+ λ1∫e_x for ISMC)", options: { breakLine: true } },
    { text: "s2 = e_θ + atan(k0·v_d·e_y)", options: { breakLine: true } },
    { text: "     (+ λ2∫e_y for ISMC)", options: {} },
  ], C.accent1, { mono: true, bodySize: 16 });
  card(s, M, 4.0, 5.9, 2.65, "3 · Reaching law", [
    { text: "ṡ = −Q·sat(s/φ) − P·s", options: { breakLine: true } },
    { text: "", options: { breakLine: true } },
    { text: "Q: switching gain (robustness)", options: { breakLine: true } },
    { text: "P: proportional rate, φ: boundary layer", options: {} },
  ], C.accent3, { mono: true, bodySize: 16 });
  card(s, M + 6.2, 4.0, 5.9, 2.65, "4 · Resulting commands", [
    { text: "ω = (ω_d + ∂α/∂v_d·v̇_d + ∂α/∂e_y·v_d sin e_θ + r2)", options: { breakLine: true } },
    { text: "      / (1 + ∂α/∂e_y·e_x)", options: { breakLine: true } },
    { text: "v = ω·e_y + v_d cos e_θ + r1", options: { breakLine: true } },
    { text: "r = Q·sat(s/φ) + P·s", options: {} },
  ], C.accent5, { mono: true, bodySize: 15 });
}
{
  const s = content("Making it work on the real robot", "Tuned values: k₀ 10, P [0.6, 1.2], Q [0.01, 0.03], φ [0.1, 0.4]; text mode uses k₀ 40.");
  const cs = [
    ["Feed-forward gain", "Divide by measured speed gain 0.87 so the robot really drives v_d"],
    ["Deadband", "Lift small commands above 0.045 m/s or the robot does not move"],
    ["Skid compensation", "Predict sideways slip v_y = −0.17·v·ω during turns"],
    ["Delay predictor", "Roll pose forward 0.16 s with the commands already sent"],
    ["Pose averaging", "0.1 s window removes the 10 Hz sawtooth"],
    ["Start alignment", "Turn in place first, then ramp; fixed a 45° start bug"],
  ];
  cs.forEach((c, i) => card(s, M + (i % 3) * 4.1, 1.4 + Math.floor(i / 3) * 2.65, 3.85, 2.4, c[0], c[1], [C.accent1, C.accent2, C.accent3][i % 3], { bodySize: 17 }));
}
{
  const s = content("Run 3: differential-drive SMC on the robot", "First complete run: RMSE 3.42 cm, max 8.3 cm, two laps.");
  img(s, "run3_full.png", M, 1.25, 8.4, 5.5, "Run 3 plots");
  stat(s, M + 8.8, 1.5, 3.3, "3.42 cm", "tracking RMSE (run 1: 13.8 cm)", C.accent1);
  stat(s, M + 8.8, 3.2, 3.3, "8.3 cm", "maximum error", C.accent2);
  stat(s, M + 8.8, 4.9, 3.3, "2 laps", "completed without intervention", C.accent3);
}

// =====================================================================
sec("Controller comparison");
divider("05", "SMC vs ISMC vs PID vs FBL", "Same errors, same feed-forward, same limits; only the feedback law changes.");
{
  const s = content("Four controllers, one interface", "All share the same robot-frame errors and output limits (0.25 m/s, 0.8 rad/s).");
  const k = [
    ["SMC", "s2 = e_θ + atan(k0·v_d·e_y);  ṡ = −Q sat(s/φ) − P s", "Robust to matched disturbances; boundary layer limits chatter", C.accent1],
    ["ISMC", "SMC + integral terms λ∫e_x, λ∫e_y in the surfaces", "Removes steady offsets (side pull, low battery); more aggressive", C.accent5],
    ["PID", "v = v_d cos e_θ + Kp e_x + Ki∫e_x;  ω = ω_d + Kp v_d e_y + Ki∫e_y + Kp e_θ", "Smooth, simple; no robustness term", C.accent3],
    ["FBL (CTC analogue)", "Look-ahead point P = p + l[cosθ, sinθ]; [v, ω] = J⁻¹(Ṗ_d + K(P_d − P))", "Exact cancellation if the model is right; sensitive to mismatch", C.accent2],
  ];
  k.forEach((c, i) => {
    const x = M + (i % 2) * 6.2, y = 1.4 + Math.floor(i / 2) * 2.7;
    card(s, x, y, 5.9, 2.45, c[0], [
      { text: c[1], options: { fontFace: "Courier New", fontSize: 13, breakLine: true, paraSpaceAfter: 8 } },
      { text: c[2], options: {} },
    ], c[3], { bodySize: 17 });
  });
}
{
  const s = content("Simulation: robustness on the identified model", "Effort-matched gains, 1 cm pose noise. PID side-pull 16.9 cm is cut off at 11 to keep scale.");
  s.addChart(pres.charts.BAR, [
    { name: "ISMC", labels: ["nominal", "delay +0.15 s", "slippery", "push 10 cm", "low battery", "side pull"], values: [0.60, 0.77, 2.81, 2.46, 1.13, 2.41] },
    { name: "FBL", labels: ["nominal", "delay +0.15 s", "slippery", "push 10 cm", "low battery", "side pull"], values: [0.40, 0.51, 1.73, 1.60, 2.85, 8.97] },
    { name: "PID", labels: ["nominal", "delay +0.15 s", "slippery", "push 10 cm", "low battery", "side pull"], values: [0.82, 1.10, 2.15, 2.66, 1.98, 16.89] },
  ], {
    x: M, y: 1.3, w: 8.2, h: 5.4, barDir: "col", barGrouping: "clustered", chartColors: [HX.accent1, HX.accent2, HX.accent3],
    showValue: true, dataLabelPosition: "outEnd", dataLabelFormatCode: "0.0", dataLabelColor: HX.dk1, dataLabelFontSize: 10,
    showTitle: true, title: "Tracking RMSE [cm] (lower is better)", showLegend: true, legendPos: "b", valAxisMinVal: 0, valAxisMaxVal: 18, ...CHART_TXT,
  });
  card(s, M + 8.5, 1.4, 3.6, 5.3, "Reading it", [
    "FBL wins when the model is right (nominal, delay, slip, push)",
    "ISMC wins under persistent unmodelled force: side pull 2.4 cm vs 9.0 (FBL) and 16.9 (PID)",
    "Low battery (gain drop): ISMC 1.1 cm best",
    "Cost: ISMC turn activity 269 vs PID 70",
  ], C.accent1, { bodySize: 14 });
}
{
  const s = content("Real robot, plain figure-8 (1 lap, 1.0 m, 60 s)", "Real runs on the same day and battery. The ISMC lower-left lobe spun off after chattering.");
  img(s, "plain_xy_3.png", M, 1.25, CW, 4.75, "ISMC FBL PID real trajectories");
  caption(s, "Dashed = reference, solid = Cartographer pose. Errors are distance to the path during tracking.", M, 6.25, CW);
}
{
  const s = content("Real-robot metrics: smoothness decides", "On hardware the pose noise dominates, so the smooth PID wins. Sim under-estimated noise.");
  table(s, [
    ["Metric", "ISMC", "FBL", "PID"],
    ["Path RMSE [cm]", "3.06", "2.24", "1.48"],
    ["95th percentile [cm]", "5.9", "5.3", "2.8"],
    ["Max error [cm]", "20.1", "8.5", "3.6"],
    ["Speed saturated [% time]", "25", "1.8", "0"],
    ["Speed total variation", "19.2", "7.2", "3.8"],
    ["Turn total variation", "32.0", "22.4", "6.3"],
  ], M, 1.35, 5.6, [2.6, 1.0, 1.0, 1.0], { fontSize: 17, rowH: 0.62 });
  img(s, "plain_speed.png", M + 5.9, 1.35, 6.2, 3.0, "Speed command over time");
  card(s, M + 5.9, 4.55, 6.2, 2.1, "Lesson", "ISMC/FBL gains tuned in a 1 cm-noise sim chatter on the real 10 Hz pose. Next: calibrate sim noise and delay to these runs and retune ISMC (k₀ 15, λ [0.5, 2], φ [0.15, 0.4]).", C.accent5, { bodySize: 17 });
}
{
  const s = content("Sim vs real: what changed the ranking", "This is the main scientific takeaway of the comparison.");
  img(s, "sim_smc_figure8_compare.png", M, 1.3, 6.4, 3.6, "Simulated SMC vs PI");
  caption(s, "Simulation: SMC vs PI on the identified model", M, 4.95, 6.4);
  bullets(s, [
    ["Sim: ", "SMC/ISMC beat PID under disturbances, as theory predicts"],
    ["Real: ", "Cartographer pose jumps at 10 Hz act like high-frequency noise"],
    ["Switching term ", "turns that noise into speed banging (0 ↔ 0.25 m/s)"],
    ["Fix path: ", "wider boundary layer φ, lower Q, filtered surface, then re-test with side pull"],
    ["FBL ", "is good but its look-ahead amplifies heading noise in tight lobes"],
  ], M + 6.8, 1.4, 5.3, 5.3, 16);
}

// =====================================================================
sec("Disturbance tests");
divider("06", "Disturbance tests: controller only", "Push tests with A* switched off, so only the controller brings the robot back.");
{
  const s = content("Test setup: smc_track (controller only)", "Same code path as navigation, only the recovery decisions are switched off. Pushes were applied by hand at random.");
  card(s, M, 1.4, 5.9, 5.25, "What is different from smc_nav", [
    "Push / pull off the path is NOT handed to A* — only the controller pulls the robot back",
    "Obstacle on path: no detour; CBF filter and hard stop still keep it safe",
    "Localization loss ends the run (no automatic A* return)",
    "Same gains, feed-forward, delay/skid compensation, governor, logging → fair comparison",
  ], C.accent2, { bodySize: 17 });
  table(s, [
    ["Run", "Path speed", "Pushes"],
    ["SMC", "0.096 m/s", "3 (22, 25, 44 cm)"],
    ["PID", "0.102 m/s", "2 (25, 27 cm)"],
    ["FBL", "0.069 m/s", "2 (24, 37 cm)"],
  ], M + 6.2, 1.45, 5.93, [1.6, 1.9, 2.43], { fontSize: 16, rowH: 0.55 });
  card(s, M + 6.2, 3.95, 5.93, 2.7, "Caveats", [
    "Random hand pushes: 2–3 per controller, different sizes",
    "FBL run was slower (size 0.7, 60 s) → results are indicative",
    "CBF blips at each push = operator's hand near the robot",
  ], C.accent5, { bodySize: 16 });
}
{
  const s = content("Runs drawn on the SLAM map", "Poses are Cartographer's map-frame estimates on map lab1; walls from the saved occupancy grid.");
  img(s, "track_on_map.png", M, 1.25, CW, 5.0, "Controller-only runs on the Cartographer map");
  caption(s, "Dashed = reference figure-8, solid = robot pose from Cartographer, X = push location. Map lab1, 5 cm cells.", M, 6.35, CW);
}
{
  const s = content("Distance to path over time", "Each spike is a hand push. Look at how fast each curve returns to zero and whether it leaves a tail.");
  img(s, "push_dev_time.png", M, 1.2, 8.3, 5.55, "Deviation over time per controller");
  card(s, M + 8.6, 1.4, 3.53, 5.25, "What it shows", [
    "FBL: drops straight back, nearly no tail",
    "PID: fast drop, small oscillating tail (~2 cm)",
    "SMC: fast first drop, then a slow 4–15 cm tail",
    "SMC 44 cm push not recovered before run end",
  ], C.accent1, { bodySize: 16 });
}
{
  const s = content("Push-by-push results", "Recovery is measured from the peak. TV ω = total variation of the turn command during recovery (steering effort).");
  table(s, [
    ["Controller", "Peak [cm]", "→ 10 cm [s]", "→ 5 cm [s]", "→ 3 cm [s]", "Tail 5–10 s [cm]", "Turn effort TV ω"],
    ["SMC", "25", "1.2", "1.5", "12.6", "6.4", "2.0"],
    ["SMC", "22", "0.4", "6.7", "8.7", "4.1", "2.3"],
    ["SMC", "44", "—", "—", "not recovered", "14.7", "1.1"],
    ["PID", "27", "0.9", "3.4", "5.5", "1.8", "0.8"],
    ["PID", "25", "3.0", "4.4", "5.3", "2.4", "0.6"],
    ["FBL", "24", "0.5", "1.1", "3.9", "1.0", "3.3"],
    ["FBL", "37", "1.5", "1.6", "4.7", "1.2", "4.4"],
  ], M, 1.35, CW, [1.7, 1.4, 1.6, 1.6, 1.9, 2.0, 1.93], { fontSize: 16, rowH: 0.52 });
  bullets(s, [
    ["FBL ", "recovers fastest (≈ 4 s to 3 cm) but steers hardest (≈ 5× PID effort)"],
    ["PID ", "≈ 5 s, smoothest commands"],
    ["SMC ", "(current gains Q = [0.01, 0.03], φ = [0.1, 0.4]) leaves a slow tail: inside the boundary layer it acts like a weak P-law"],
  ], M, 5.75, CW, 1.1, 16);
}
{
  const s = content("General comparison across all experiments", "Each row is a different experiment; real-robot rows are what counts for the final verdict.");
  table(s, [
    ["Experiment", "SMC", "ISMC", "PID", "FBL (CTC-type)"],
    ["Sim nominal RMSE [cm]", "—", "0.60", "0.82", "0.40"],
    ["Sim side pull RMSE [cm]", "—", "2.41", "16.9", "8.97"],
    ["Real plain figure-8 RMSE [cm]", "3.42*", "3.06", "1.48", "2.24"],
    ["Real max error [cm]", "8.3*", "20.1", "3.6", "8.5"],
    ["Real push: time to 3 cm [s]", "8.7–12.6", "—", "5.3–5.5", "3.9–4.7"],
    ["Real push: tail after 5–10 s [cm]", "4–15", "—", "≈ 2", "≈ 1"],
    ["Steering effort", "medium", "high (chatter)", "low", "high"],
  ], M, 1.35, CW, [3.9, 1.9, 2.0, 1.9, 2.43], { fontSize: 16, rowH: 0.56 });
  s.addText("* SMC plain number is run 3 (2 laps, earlier session); ISMC dropped after real-robot chatter.", { x: M, y: 5.95, w: CW, h: 0.35, fontSize: 13, italic: true, color: C.text2, margin: 0, isTextBox: true });
  s.addText([
    { text: "Verdict so far: ", options: { bold: true } },
    { text: "PID is the best all-rounder on this robot, FBL the fastest to recover, and SMC needs a stronger reaching law (higher Q, smaller φ) to show its robustness on hardware." },
  ], { x: M, y: 6.3, w: CW, h: 0.55, fontSize: 16, color: C.text1, margin: 0, isTextBox: true });
}

// =====================================================================
sec("Navigation");
divider("07", "Navigation: recovery from pushes and obstacles", "Nav2-inspired, but built around the SMC tracker.");
{
  const s = content("Navigation architecture (smc_nav)", "The controller never sees obstacles directly; the planner gives it a path, the CBF filters its output.");
  box(s, M, 1.5, 2.6, 1.0, "Cartographer pose\n+ lidar scan", HX.accent2, HX.lt1, 14);
  box(s, M + 3.3, 1.5, 2.8, 1.0, "Progress governor\n(target on path)", HX.dk2, HX.lt1, 14);
  box(s, M + 6.8, 1.5, 2.4, 1.0, "SMC controller", HX.accent1, HX.lt1, 15);
  box(s, M + 9.8, 1.5, 2.3, 1.0, "CBF safety filter", HX.accent5, HX.lt1, 14);
  arrow(s, M + 2.62, 2.0, M + 3.28, 2.0); arrow(s, M + 6.12, 2.0, M + 6.78, 2.0); arrow(s, M + 9.22, 2.0, M + 9.78, 2.0);
  box(s, M + 9.8, 3.0, 2.3, 0.8, "/cmd_vel → motors", HX.accent4, HX.lt1, 14);
  arrow(s, M + 10.95, 2.52, M + 10.95, 2.98);
  // state machine
  box(s, M + 1.0, 4.4, 2.4, 0.9, "TRACK", HX.accent3, HX.lt1, 18);
  box(s, M + 5.2, 4.4, 2.4, 0.9, "REJOIN (A*)", HX.accent1, HX.lt1, 18);
  box(s, M + 9.3, 4.4, 2.4, 0.9, "HOLD / RECOVER", HX.accent5, HX.lt1, 15);
  arrow(s, M + 3.42, 4.7, M + 5.18, 4.7); arrow(s, M + 5.18, 5.0, M + 3.42, 5.0); arrow(s, M + 7.62, 4.85, M + 9.28, 4.85);
  s.addText("pushed > 0.15 m for 0.3 s\nor path blocked", { x: M + 3.4, y: 3.85, w: 1.9, h: 0.8, fontSize: 12, color: C.text2, align: "center", margin: 0, isTextBox: true });
  s.addText("back on path → REJOINED", { x: M + 3.3, y: 5.15, w: 2.0, h: 0.6, fontSize: 12, color: C.text2, align: "center", margin: 0, isTextBox: true });
  s.addText("stale pose / watchdog / no route", { x: M + 7.6, y: 5.0, w: 1.7, h: 0.8, fontSize: 12, color: C.text2, align: "center", margin: 0, isTextBox: true });
  s.addText("State is kept: progress s along the path, checkpoint where tracking was left, A* route.", { x: M, y: 6.1, w: CW, h: 0.5, fontSize: 16, color: C.text1, margin: 0, isTextBox: true, italic: true });
}
{
  const s = content("Layer 1: progress governor and push detection", "Without the governor, a time-based reference runs away while the robot is blocked.");
  card(s, M, 1.4, 5.9, 5.25, "Progress-based reference (not time-based)", [
    "s_prog = projection of robot onto path, forward-only",
    "Target s_tgt moves at path speed but is clamped:",
    "s_prog − 0.10 ≤ s_tgt ≤ s_prog + 0.35 (lead)",
    "Robot blocked → target waits; no huge catch-up error",
    "Fixed bug: target was dragged with robot → 35 % overspeed",
  ], C.accent2, { bodySize: 17 });
  card(s, M + 6.2, 1.4, 5.9, 5.25, "When do we leave the path?", [
    "Deviation > 0.15 m for 0.3 s (debounce) → PUSHED",
    "Lidar sees obstacle on path ahead → OBSTACLE",
    "Pushed > 0.25 m → return to exact checkpoint",
    "Smaller → rejoin forward along the path (never loop back)",
    "Fixed bug: wobble false triggers and loops to checkpoint behind",
  ], C.accent1, { bodySize: 17 });
}
{
  const s = content("Layer 2: A* rejoin planner in detail", "Planning is fast (≈ 44 ms on the Pi), so it can replan whenever needed.");
  const k = [
    ["Grid", "Local lidar grid, 5 cm cells, 4 × 4 m around robot; obstacles inflated by 0.30 m"],
    ["Goal", "Point on reference path past the blocked stretch (s_left + margin), not the nearest point"],
    ["Cost", "Path length + corridor cost w_corr · distance from reference → stays near the figure-8"],
    ["Execution", "Turn in place towards route, then track route with the same SMC; route becomes RefPath"],
    ["Replanning", "Only on need: route blocked, stall, or end of route — no oscillating replans"],
    ["Exit", "Close to path and heading aligned → REJOINED, continue at saved progress"],
  ];
  k.forEach((c, i) => card(s, M + (i % 3) * 4.1, 1.4 + Math.floor(i / 3) * 2.65, 3.85, 2.4, c[0], c[1], [C.accent1, C.accent2, C.accent3][i % 3], { bodySize: 17 }));
}
{
  const s = content("A* rejoin in simulation: six scenarios", "All seven test scenarios finish with no collision; six shown. Red = A* rejoin, blue = tracking, grey = people.");
  img(s, "rejoin12.png", M, 1.25, 8.6, 5.5, "A* rejoin scenarios");
  card(s, M + 8.9, 1.4, 3.2, 5.3, "Fake-world tests", [
    "Push → rejoin in 5.4 s, RMSE 1.3 cm",
    "Person + push → no collision, 0.35 m clearance, RMSE 2.6 cm",
    "Push 1 m sideways → straight back",
    "33 unit tests pass",
  ], C.accent3, { bodySize: 17 });
}
{
  const s = content("Layer 3: safety — CBF filter and watchdogs", "CBF runs on the delay-predicted pose so the 0.2 s lag does not eat the safety margin.");
  card(s, M, 1.4, 5.9, 5.25, "Control barrier function filter", [
    { text: "h = d_min − D,  D = 0.20 m", options: { fontFace: "Courier New", breakLine: true } },
    { text: "require  ḣ ≥ −γ h,  γ = 1.5", options: { fontFace: "Courier New", breakLine: true } },
    { text: "", options: { breakLine: true } },
    { text: "Check point l = 0.10 m ahead of the robot", options: { bullet: true, breakLine: true } },
    { text: "Speed towards obstacle is scaled down just enough", options: { bullet: true, breakLine: true } },
    { text: "Hard stop below 0.25 m", options: { bullet: true, breakLine: true } },
    { text: "Planner inflation (0.30) > CBF distance so they don't fight", options: { bullet: true } },
  ], C.accent5, { bodySize: 17 });
  card(s, M + 6.2, 1.4, 5.9, 5.25, "Watchdogs", [
    "Actuation: gyro vs turn command, motion vs 'still' command over 0.5 s → stop if robot does not obey",
    "Localization: stale pose / scan, pose jump → hold zero, wait, resume to checkpoint",
    "Stall: no progress on A* route → replan",
    "E-stop: joystick Circle, mp.sh s, Ctrl-C in controller terminal",
  ], C.accent2, { bodySize: 17 });
}
{
  const s = content("Real obstacle test (ISMC)", "Person stepped onto the figure-8; robot planned around and came back to the path.");
  const ev = [["9.9 s", "OBSTACLE at s = 1.23 m", HX.accent5], ["9.9 s", "A* route 1.73 m in 44 ms", HX.accent1], ["17.2 s", "REJOINED at s = 3.29 m", HX.accent3], ["end", "Done 99 %, min clearance 0.54 m", HX.accent2]];
  ev.forEach((e, i) => {
    const x = M + i * 3.1;
    box(s, x, 1.7, 2.8, 1.0, e[0], e[2], HX.lt1, 22);
    s.addText(e[1], { x, y: 2.85, w: 2.8, h: 0.9, fontSize: 16, color: C.text1, align: "center", valign: "top", margin: 0, isTextBox: true });
    if (i < 3) arrow(s, x + 2.82, 2.2, x + 3.08, 2.2);
  });
  img(s, "rviz_fbl_run.png", M, 3.95, 5.0, 2.75, "RViz view of a run");
  caption(s, "RViz during a real run", M, 6.55, 5.0);
  card(s, M + 5.4, 3.95, 6.73, 2.75, "What happened", ["Lidar grid marked the person on the path ahead", "A* goal placed past the blocked stretch, route kept 0.54 m away", "Robot rejoined forward and finished the lap"], C.accent1, { bodySize: 17 });
}

// =====================================================================
sec("Text writing");
divider("08", "Writing ANISH on the floor", "Same controller and governor, new reference generator.");
{
  const s = content("Text mode: letters as trajectories", "Corners are handled as stop-turn-go; strokes as straight segments tracked with high k₀.");
  img(s, "anish_path.png", M, 1.3, 7.5, 2.2, "ANISH planned path");
  caption(s, "Planned path: strokes (ink) and pen-up moves", M, 3.5, 7.5);
  img(s, "anish_sim.png", M, 3.95, 7.5, 2.2, "ANISH simulated");
  caption(s, "Simulated robot on the identified model", M, 6.15, 7.5);
  stat(s, M + 8.0, 1.4, 4.1, "8.35 m", "path, 17 corners, 2.1 × 0.5 m letters", C.accent6);
  stat(s, M + 8.0, 3.0, 4.1, "77 %", "ink within 2 cm with k₀ 40 (55 % with k₀ 10)", C.accent1);
  stat(s, M + 8.0, 4.6, 4.1, "1.23 cm", "mean gap, p95 2.7 cm, all 18 corners", C.accent3);
}

// =====================================================================
sec("Summary");
{
  const s = content("Tooling that made it repeatable", "Everything is one command per terminal; RUNBOOK.md lists them.");
  table(s, [
    ["Tool", "What it does"],
    ["mp.sh", "status, hardware up, stop all, vault unlock/lock, lidar restart, e-stop"],
    ["carto.sh", "mapping, save map, localize on saved map, RViz"],
    ["smc.sh", "deploy + build on robot, load controllers, nav / write / go / stop, pull logs, plot"],
    ["joy_teleop.py", "DS4 teleop with deadman, speed scaling, e-stop"],
    ["ident.py / model_fit.py", "step tests, model identification, closed-loop replay"],
    ["Unit tests", "33 tests: control laws, planner, A* rejoin, recovery, localization, text"],
    ["Vault", "gocryptfs: code on shared robot is encrypted when locked / powered off"],
  ], M, 1.35, CW, [3.2, 8.93], { fontSize: 18, rowH: 0.62 });
}
{
  const s = pres.addSlide({ masterName: "TITLE_DARK", sectionTitle: section });
  s.addText("Results and next steps", { x: M, y: 0.5, w: CW, h: 0.8, fontFace: "Cambria", fontSize: 34, bold: true, color: C.background1, margin: 0, isTextBox: true });
  const r = [["13.8 → 3.4 cm", "SMC tracking error after\nswitching to diff-drive model"], ["1.5 cm", "best real RMSE (PID);\nFBL 2.2, ISMC 3.1"], ["≈ 4 s", "FBL push recovery to 3 cm\n(PID ≈ 5 s, SMC 9–13 s)"], ["99 %", "path completed around a\nperson with A* rejoin"]];
  r.forEach((v, i) => {
    s.addText(v[0], { x: M + i * 3.05, y: 1.6, w: 2.95, h: 0.9, fontSize: 30, bold: true, color: C.accent1, margin: 0, isTextBox: true, fontFace: "Cambria" });
    s.addText(v[1], { x: M + i * 3.05, y: 2.5, w: 2.9, h: 0.9, fontSize: 16, color: C.background2, margin: 0, isTextBox: true, valign: "top" });
  });
  s.addText("Next", { x: M, y: 3.9, w: 4, h: 0.5, fontSize: 22, bold: true, color: C.background1, margin: 0, isTextBox: true });
  const nx = ["Retune SMC reaching law (higher Q, smaller φ) and repeat push tests with equal size/speed for all",
    "Plain run of the original SMC for a fair 4-way table",
    "Physical disturbance tests: side pull, drag sled, off-centre load, slope, bump, tether",
    "Joystick override that pauses smc_nav; tighter blocked-path margin"];
  s.addText(nx.map((t, i) => ({ text: t, options: { bullet: { indent: 16 }, breakLine: i < nx.length - 1, paraSpaceAfter: 6 } })), { x: M, y: 4.45, w: CW, h: 2.4, fontSize: 19, color: C.background1, margin: 0, isTextBox: true, valign: "top" });
}

(async () => {
  await pres.writeFile({ fileName: OUT });
  await applyTheme(OUT, THEME);
  console.log("wrote", OUT);
})();
