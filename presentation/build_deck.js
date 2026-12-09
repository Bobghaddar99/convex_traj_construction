// Builds the OTPWR reproduction + extensions deck.
// Shapes whose objectName starts with "aN_" fade in on click N (added by animate.py).
const pptxgen = require("pptxgenjs");
const path = require("path");
const { applyTheme } = require("/home/ibrahim/.claude/skills/synced/ad526996-1553-48d0-94a7-a3806a2c90f3_1d23afc3-d6a1-4fed-9f1f-c59985e20981/pptx/scripts/apply_theme.js");

const CODES = "/home/ibrahim/Desktop/convex/codes";
const OUT = process.argv[2];

const THEME = {
  name: "OTPWR",
  headFontFace: "Cambria",
  bodyFontFace: "Calibri",
  colors: {
    dk1: "17202A", lt1: "FFFFFF", dk2: "0E3B43", lt2: "EAF2F3",
    accent1: "0F766E", accent2: "D9482B", accent3: "2E9E5B", accent4: "F2B134",
    accent5: "5B6C7A", accent6: "8FB8BD", hlink: "0F766E", folHlink: "5B6C7A",
  },
};
const HEX = THEME.colors;

const pres = new pptxgen();
pres.layout = "LAYOUT_WIDE";            // 13.333 x 7.5 in
pres.title = "OTPWR: reproduction and extensions";
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };
const C = pres.SchemeColor;
const W = 13.333;

// ----------------------------------------------------------------- layouts
pres.defineSlideMaster({
  title: "TITLE",
  background: { color: C.text2 },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: 0.8, y: 2.0, w: 11.7, h: 1.9,
        fontFace: THEME.headFontFace, fontSize: 44, bold: true, color: C.background1, valign: "bottom", align: "left" },
        text: "Title" } },
    { placeholder: { options: { name: "body", type: "body", x: 0.8, y: 4.1, w: 11.0, h: 1.2,
        fontSize: 20, color: C.accent6, valign: "top" }, text: "Subtitle" } },
  ],
});
pres.defineSlideMaster({
  title: "SECTION",
  background: { color: C.text2 },
  objects: [
    { placeholder: { options: { name: "body", type: "body", x: 0.8, y: 2.3, w: 6, h: 0.6,
        fontSize: 18, bold: true, color: C.accent4, charSpacing: 4 }, text: "PART" } },
    { placeholder: { options: { name: "title", type: "title", x: 0.8, y: 2.9, w: 11.7, h: 1.4,
        fontFace: THEME.headFontFace, fontSize: 42, bold: true, color: C.background1, valign: "top", align: "left" },
        text: "Section" } },
  ],
});
pres.defineSlideMaster({
  title: "CONTENT",
  background: { color: C.background1 },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: 0.6, y: 0.25, w: 12.1, h: 1.0,
        fontFace: THEME.headFontFace, fontSize: 28, bold: true, color: C.text2, valign: "middle", align: "left" },
        text: "Title" } },
    { text: { text: "OTPWR: reproduction and extensions", options: { x: 0.6, y: 7.05, w: 6, h: 0.3,
        fontSize: 10, color: C.accent5, margin: 0 } } },
  ],
  slideNumber: { x: 12.3, y: 7.05, w: 0.5, h: 0.3, fontSize: 10, color: C.accent5, align: "right" },
});
pres.defineSlideMaster({
  title: "CLOSING",
  background: { color: C.text2 },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: 0.6, y: 0.3, w: 12.1, h: 0.95,
        fontFace: THEME.headFontFace, fontSize: 30, bold: true, color: C.background1, valign: "middle", align: "left" },
        text: "Title" } },
  ],
  slideNumber: { x: 12.3, y: 7.05, w: 0.5, h: 0.3, fontSize: 10, color: C.accent6, align: "right" },
});

// ----------------------------------------------------------------- helpers
const SIZES = {
  "path_search/results/paper_map_1.png": [1650, 1500],
  "path_search/results/dwa_pure_tuned/overview.png": [2115, 1740],
  "turtlebot3_house_slam/slam_results/2_paths/04_diagonal_dwa_trajectories.png": [2040, 840],
  "trajectory/evaluation/overview.png": [1800, 1200],
  "trajectory/evaluation/slam_B_middle_room/profiles.png": [1350, 1500],
  "trajectory/path/results/rrt_star_socp/trajectories.png": [1950, 975],
  "trajectory/path/results/rrt_star_socp/seed_statistics.png": [2250, 570],
  "trajectory/evaluation/slam_B_middle_room/paths.png": [1050, 1050],
  "trajectory/path/results/rrt_star/paper_fig10_vs_ours.png": [2700, 960],
  "trajectory/slam/results/rrt_star_slam/B_middle_room_comparison.png": [2250, 975],
  "turtlebot3_house_slam/slam_results/6_dwa_figures/diagonal_goal_B_map.png": [1597, 957],
  "turtlebot3_house_slam/slam_results/6_dwa_figures/diagonal_goal_B_velocity_acceleration.png": [1939, 939],
};

// Picture fitted inside the box (keeps aspect ratio, centred), on a light card.
function image(slide, rel, x, y, w, h, name, alt) {
  const [pw, ph] = SIZES[rel];
  const s = Math.min(w / pw, h / ph);
  const iw = pw * s, ih = ph * s;
  slide.addImage({ path: path.join(CODES, rel), x: x + (w - iw) / 2, y: y + (h - ih) / 2, w: iw, h: ih,
                   objectName: name, altText: alt });
}

function card(slide, x, y, w, h, name, fill = C.background2) {
  slide.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y, w, h, rectRadius: 0.12, objectName: name,
    fill: { color: fill }, line: { type: "none" } });
}

// Big number + label inside a tinted card.
function stat(slide, x, y, w, h, big, label, color, name, size = 34) {
  card(slide, x, y, w, h, name + "_bg");
  slide.addText(big, { x: x + 0.25, y: y + 0.12, w: w - 0.5, h: h * 0.5, fontSize: size, bold: true,
    color, fontFace: THEME.headFontFace, valign: "bottom", margin: 0, isTextBox: true, objectName: name + "_num" });
  slide.addText(label, { x: x + 0.25, y: y + h * 0.5 + 0.12, w: w - 0.5, h: h * 0.5 - 0.22, fontSize: 14,
    color: C.text1, valign: "top", margin: 0, isTextBox: true, objectName: name + "_lbl" });
}

// Numbered circle badge (the deck's motif).
function badge(slide, x, y, n, color, name, d = 0.55) {
  slide.addShape(pres.shapes.OVAL, { x, y, w: d, h: d, fill: { color }, line: { type: "none" }, objectName: name + "_c" });
  slide.addText(String(n), { x, y, w: d, h: d, fontSize: 20, bold: true, color: C.background1, align: "center",
    valign: "middle", margin: 0, isTextBox: true, objectName: name + "_n" });
}

// Card with a badge, bold heading and body text.
function stepCard(slide, x, y, w, h, n, color, head, body, name, fill, bodySize = 16) {
  card(slide, x, y, w, h, name + "_bg", fill);
  badge(slide, x + 0.3, y + 0.3, n, color, name + "_b");
  slide.addText(head, { x: x + 1.05, y: y + 0.25, w: w - 1.3, h: 0.65, fontSize: 18, bold: true, color: C.text2,
    valign: "middle", margin: 0, isTextBox: true, objectName: name + "_h" });
  slide.addText(body, { x: x + 0.3, y: y + 1.05, w: w - 0.6, h: h - 1.25, fontSize: bodySize, color: C.text1,
    valign: "top", margin: 0, isTextBox: true, objectName: name + "_t", paraSpaceAfter: 6 });
}

function bullets(items) {
  return items.map((t, i) => ({ text: t, options: { bullet: true, breakLine: i < items.length - 1 } }));
}

const content = (section) => pres.addSlide({ masterName: "CONTENT", sectionTitle: section });
const TABLE_HEAD = { bold: true, color: HEX.lt1, fill: { color: HEX.dk2 }, fontSize: 14, valign: "middle" };

// ================================================================= INTRO
pres.addSection({ title: "Introduction" });
{
  const s = pres.addSlide({ masterName: "TITLE", sectionTitle: "Introduction" });
  s.addText("Optimal Trajectory Planning for Wheeled Robots", { placeholder: "title" });
  s.addText("Reproducing OTPWR (Luo et al., Machines 2024) and extending it with convex trajectory optimization",
            { placeholder: "body" });
  s.addText("Path search  ·  DWA  ·  Minimum-snap QP  ·  Adaptive-time SOCP  ·  RRT*  ·  SLAM", {
    x: 0.8, y: 5.6, w: 11.7, h: 0.5, fontSize: 16, color: C.accent4, margin: 0, isTextBox: true,
    objectName: "a1_tags" });
  s.addNotes("Two parts: first we reproduce the paper's pipeline, then we test our additions on the same maps and on a SLAM map.");
}
{
  const s = content("Introduction");
  s.addText("Two parts: reproduce the paper, then extend it", { placeholder: "title" });
  stepCard(s, 0.6, 1.7, 5.9, 3.9, 1, C.accent1, "Part 1: Reproduce the paper",
    bullets(["Diagonal A* path search (Sec. 5.1)", "DWA trajectory tracking (Sec. 5.2)",
             "Minimum-snap QP trajectory (Sec. 4, Fig. 10)", "SLAM map + Nav2 in a Gazebo house"]), "a1_p1", undefined, 18);
  stepCard(s, 6.85, 1.7, 5.9, 3.9, 2, C.accent3, "Part 2: What we added",
    bullets(["Adaptive-time SOCP with true speed and acceleration limits", "RRT* waypoints smoothed by QP and SOCP",
             "Tests on the house SLAM map", "One evaluation that judges every method by the same rules"]), "a2_p2", undefined, 18);
  s.addText("Same maps, same limits (0.5 m/s, 0.2 m/s²), same scoring for every method.", {
    x: 0.6, y: 5.95, w: 12.1, h: 0.6, fontSize: 17, italic: true, color: C.accent1, margin: 0, isTextBox: true,
    objectName: "a3_note" });
  s.addNotes("Part 1 checks that we can get the paper's numbers. Part 2 asks whether a convex SOCP can do better than the paper's QP.");
}

// ================================================================= PART 1
pres.addSection({ title: "Part 1: Paper reproduction" });
{
  const s = pres.addSlide({ masterName: "SECTION", sectionTitle: "Part 1: Paper reproduction" });
  s.addText("PART 1", { placeholder: "body" });
  s.addText("Reproducing the paper", { placeholder: "title" });
}
{
  const s = content("Part 1: Paper reproduction");
  s.addText("The paper chains three planners into one pipeline", { placeholder: "title" });
  const steps = [
    ["Grid map", "Obstacles on a 10 × 10 m grid, 1 m cells", C.accent5],
    ["Diagonal A*", "Shortest waypoint path; diagonal heuristic with tie-break p", C.accent1],
    ["Min-snap QP", "5th-order polynomials through the waypoints; |v|, |a| limits", C.accent1],
    ["DWA", "Tracks the waypoints and avoids obstacles on-line", C.accent1],
  ];
  const bw = 2.6, gap = 0.55, x0 = 0.6, y = 2.2;
  steps.forEach(([head, body, color], i) => {
    const x = x0 + i * (bw + gap);
    const tag = `a${i + 1}_s${i}`;
    card(s, x, y, bw, 3.2, tag + "_bg");
    badge(s, x + 0.3, y + 0.3, i + 1, color, tag + "_b");
    s.addText(head, { x: x + 0.3, y: y + 1.05, w: bw - 0.5, h: 0.6, fontSize: 17, bold: true, color: C.text2,
      margin: 0, isTextBox: true, objectName: tag + "_h" });
    s.addText(body, { x: x + 0.3, y: y + 1.7, w: bw - 0.5, h: 1.3, fontSize: 15, color: C.text1, valign: "top",
      margin: 0, isTextBox: true, objectName: tag + "_t" });
    if (i < steps.length - 1)
      s.addShape(pres.shapes.RIGHT_ARROW, { x: x + bw + 0.1, y: y + 1.35, w: gap - 0.2, h: 0.5,
        fill: { color: C.accent6 }, line: { type: "none" }, objectName: `a${i + 2}_arrow${i}` });
  });
  s.addText("We rebuilt every stage in Python and ran it on the paper's own maps, then in a simulated house.", {
    x: 0.6, y: 5.9, w: 12.1, h: 0.6, fontSize: 16, italic: true, color: C.accent1, margin: 0, isTextBox: true,
    objectName: "a5_note" });
}
{
  const s = content("Part 1: Paper reproduction");
  s.addText("Diagonal A* finds the same shortest path with 4× fewer nodes than Dijkstra", { placeholder: "title" });
  image(s, "path_search/results/paper_map_1.png", 0.6, 1.4, 6.2, 5.5, "a1_img",
        "Four searches on the paper's Grid Map 1");
  s.addChart(pres.charts.BAR, [{ name: "Expanded nodes", labels: ["Dijkstra", "Euclidean A*", "Diagonal A*", "Manhattan A*"],
      values: [63, 27, 16, 11] }], {
    x: 7.1, y: 1.4, w: 5.6, h: 3.2, objectName: "a2_chart", barDir: "bar",
    chartColors: [HEX.accent5, HEX.accent6, HEX.accent1, HEX.accent4],
    showTitle: true, title: "Expanded nodes on Grid Map 1 (all paths 12.49 m)", titleFontSize: 13,
    titleColor: HEX.dk2, titleFontFace: "+mn-lt",
    showValue: true, dataLabelPosition: "outEnd", dataLabelFontSize: 12, dataLabelColor: HEX.dk1, dataLabelFontFace: "+mn-lt",
    catAxisLabelColor: HEX.accent5, valAxisLabelColor: HEX.accent5, catAxisLabelFontFace: "+mn-lt",
    valAxisLabelFontFace: "+mn-lt", catAxisLabelFontSize: 12, valAxisHidden: true,
    valGridLine: { style: "none" }, catGridLine: { style: "none" }, showLegend: false, catAxisOrientation: "maxMin",
  });
  card(s, 7.1, 4.9, 5.6, 1.9, "a3_note_bg");
  s.addText([
    { text: "Why not Manhattan? ", options: { bold: true, color: HEX.accent2 } },
    { text: "It expands fewest nodes but overestimates diagonal moves: on random map 2 its path is 15.66 m instead of the optimal 14.49 m." },
  ], { x: 7.35, y: 5.05, w: 5.1, h: 1.6, fontSize: 15, color: C.text1, valign: "middle", margin: 0, isTextBox: true,
       objectName: "a3_note" });
  s.addNotes("Matches the paper's Tables 1 and 2: diagonal A* keeps optimality and cuts the search.");
}
{
  const s = content("Part 1: Paper reproduction");
  s.addText("DWA fails most maps with the paper's weights; tuned weights reach every goal", { placeholder: "title" });
  image(s, "path_search/results/dwa_pure_tuned/overview.png", 0.6, 1.4, 6.9, 5.5, "a1_img",
        "Diagonal A* plus tuned DWA on six random maps");
  stat(s, 7.9, 1.5, 4.8, 1.6, "16 / 100", "test maps reached with the paper's Table 3 weights (73 left the map)",
       C.accent2, "a2_st1");
  stat(s, 7.9, 3.35, 4.8, 1.6, "100 / 100", "reached with tuned weights, no collision (only the weights changed)",
       C.accent3, "a3_st2");
  card(s, 7.9, 5.2, 4.8, 1.6, "a4_port_bg");
  s.addText("Our Python DWA is a line-by-line port of the MATLAB sample the paper uses; it matches the original step for step in Octave.",
    { x: 8.15, y: 5.3, w: 4.3, h: 1.4, fontSize: 14, color: C.text1, valign: "middle", margin: 0, isTextBox: true,
      objectName: "a4_port" });
}
{
  const s = content("Part 1: Paper reproduction");
  s.addText("Our minimum-snap QP reproduces the paper's Fig. 10", { placeholder: "title" });
  image(s, "trajectory/path/results/rrt_star/paper_fig10_vs_ours.png", 0.6, 1.3, 12.1, 4.3, "a1_img",
        "Paper Figure 10 next to our velocity and acceleration profiles");
  const rows = [["65.4 s", "total time (paper ≈ 65)"], ["0.36 m/s", "peak vx (paper ≈ 0.40)"],
                ["0.25 m/s", "peak vy (paper ≈ 0.27)"], ["−0.12 m/s²", "min ax (paper ≈ −0.15)"]];
  rows.forEach(([big, lab], i) => stat(s, 0.6 + i * 3.1, 5.7, 2.85, 1.25, big, lab, C.accent1, `a2_f${i}`, 24));
  s.addNotes("Same Figure 9 map, A* waypoints, 0.2 m/s reference speed. Shapes and timing match; our peaks are slightly smaller.");
}
{
  const s = content("Part 1: Paper reproduction");
  s.addText("In a simulated house, DWA reaches only 3 of 9 goals with the paper's settings", { placeholder: "title" });
  image(s, "turtlebot3_house_slam/slam_results/6_dwa_figures/diagonal_goal_B_map.png", 0.6, 1.3, 8.6, 5.5, "a1_img",
        "Diagonal A* plus DWA to goal B: paper weights reach it, alternative weights stop 2 m short");
  stat(s, 9.5, 1.4, 3.2, 1.6, "3 / 9", "goals reached with the paper's Table 3 weights", C.accent2, "a2_p");
  stat(s, 9.5, 3.2, 3.2, 1.6, "0 / 9", "with alternative weights (tuned on two other goals)", C.accent2, "a3_o");
  card(s, 9.5, 5.0, 3.2, 1.8, "a4_cap_bg");
  s.addText("TurtleBot3 house in Gazebo · SLAM Toolbox map · Nav2 pure DWA (DWB) · 3 runs per goal · simulation only",
    { x: 9.7, y: 5.05, w: 2.8, h: 1.7, fontSize: 13, color: C.text1, valign: "middle", margin: 0, isTextBox: true,
      objectName: "a4_cap" });
  s.addNotes("Goal B, Diagonal A* plan. Orange: the paper-weight run that reached the goal. Green: the best alternative-weight run, which aborted 2.0 m short. Only runs that reached the goal are drawn, or the closest failed run when none did.");
}
{
  const s = content("Part 1: Paper reproduction");
  s.addText("DWA's sudden stops reach 13× its own acceleration limit", { placeholder: "title" });
  image(s, "turtlebot3_house_slam/slam_results/6_dwa_figures/diagonal_goal_B_velocity_acceleration.png", 0.6, 1.3, 12.1, 4.2,
        "a1_img", "Commanded speed and acceleration of DWA to goal B, paper and alternative weights");
  stat(s, 0.6, 5.6, 3.85, 1.3, "6.3 m/s²", "paper weights, one-step stop", C.accent2, "a2_d1", 24);
  stat(s, 4.75, 5.6, 3.85, 1.3, "0.70 m/s", "paper peak speed, reached in 32.2 s", C.accent1, "a3_d2", 24);
  stat(s, 8.9, 5.6, 3.85, 1.3, "1.20 m/s", "alternative weights, 2.0 m short", C.accent5, "a4_d3", 24);
  s.addNotes("|a| is the change of the commanded speed per 0.1 s control step. Outside the stops DWA stays at its 0.5 m/s² limit. Simulation only.");
}
{
  const s = content("Part 1: Paper reproduction");
  s.addText("Part 1 takeaways", { placeholder: "title" });
  stepCard(s, 0.6, 1.6, 3.85, 3.6, 1, C.accent3, "Reproduced",
    "A* tables, the QP's Figure 10 and the DWA pipeline all match the paper on its own maps.", "a1_k1", undefined, 17);
  stepCard(s, 4.75, 1.6, 3.85, 3.6, 2, C.accent4, "Sensitive",
    "DWA success depends on its weights: 16/100 maps with the paper's values, 100/100 after tuning.", "a2_k2", undefined, 17);
  stepCard(s, 8.9, 1.6, 3.85, 3.6, 3, C.accent2, "Gap we found",
    "The QP checks speed and acceleration only at the waypoints. Between them the limits can break, and segment times are fixed by hand.",
    "a3_k3", undefined, 17);
  card(s, 0.6, 5.55, 12.15, 1.15, "a4_next_bg", C.text2);
  s.addText("Part 2: replace the QP with a convex SOCP that enforces the limits along the whole curve and chooses the time.", {
    x: 0.9, y: 5.55, w: 11.6, h: 1.15, fontSize: 18, bold: true, color: C.background1, valign: "middle", margin: 0,
    isTextBox: true, objectName: "a4_next" });
}

// ================================================================= PART 2
pres.addSection({ title: "Part 2: Our additions" });
{
  const s = pres.addSlide({ masterName: "SECTION", sectionTitle: "Part 2: Our additions" });
  s.addText("PART 2", { placeholder: "body" });
  s.addText("What we added and tested", { placeholder: "title" });
}
{
  const s = content("Part 2: Our additions");
  s.addText("Between waypoints the QP's acceleration reaches 3.3× the limit", { placeholder: "title" });
  image(s, "trajectory/evaluation/slam_B_middle_room/profiles.png", 0.6, 1.3, 5.6, 5.6, "a1_img",
        "Speed and acceleration of QP and SOCP on SLAM route B");
  stat(s, 6.7, 1.5, 6.0, 1.6, "0.66 m/s²", "QP peak acceleration on SLAM route B (limit 0.20)", C.accent2, "a2_qp");
  stat(s, 6.7, 3.35, 6.0, 1.6, "0.20 m/s²", "SOCP peak acceleration on the same route", C.accent3, "a3_socp");
  card(s, 6.7, 5.2, 6.0, 1.6, "a4_why_bg");
  s.addText("Waypoints on the SLAM map are only 0.2 m apart, so the QP accelerates hard between them where no limit is checked.",
    { x: 6.95, y: 5.3, w: 5.5, h: 1.4, fontSize: 15, color: C.text1, valign: "middle", margin: 0, isTextBox: true,
      objectName: "a4_why" });
}
{
  const s = content("Part 2: Our additions");
  s.addText("Adaptive-time SOCP: true limits along the whole curve, shortest time", { placeholder: "title" });
  card(s, 0.6, 1.4, 12.1, 1.15, "a1_obj_bg", C.text2);
  s.addText([
    { text: "minimize  ", options: { bold: true, color: HEX.accent4 } },
    { text: "Σ integrated squared snap    ", options: { color: HEX.lt1 } },
    { text: "subject to  ", options: { bold: true, color: HEX.accent4 } },
    { text: "pass the waypoints · start and stop at rest · v, a, jerk continuous", options: { color: HEX.lt1 } },
  ], { x: 0.9, y: 1.4, w: 11.5, h: 1.15, fontSize: 17, valign: "middle", margin: 0, isTextBox: true, objectName: "a1_obj" });
  stepCard(s, 0.6, 2.85, 3.85, 3.3, 1, C.accent1, "Normalize time",
    "Tᵢ = α·T̄ᵢ with T̄ᵢ = dᵢ / 0.2 m/s, the QP's own timing; τ = t / Tᵢ ∈ [0, 1]. α < 1 is faster than the QP.", "a2_n1");
  stepCard(s, 4.75, 2.85, 3.85, 3.3, 2, C.accent1, "Cone limits",
    "‖p′(τ) / T̄ᵢ‖ ≤ v_max·α\n‖p″(τ) / T̄ᵢ²‖ ≤ a_max·α²\nat 20 points per segment: a convex SOCP.", "a3_n2");
  stepCard(s, 8.9, 2.85, 3.85, 3.3, 3, C.accent3, "Bisection on α",
    "A larger α only loosens the limits, so feasibility is monotone. The smallest feasible α gives the shortest time.", "a4_n3");
  s.addNotes("The QP checks |vx|, |vy| per axis at junctions. The SOCP bounds the Euclidean norms everywhere it samples, and chooses the total time.");
}
{
  const s = content("Part 2: Our additions");
  s.addText("Judged by the same rules, only the SOCP stays within the limits on every map", { placeholder: "title" });
  image(s, "trajectory/evaluation/overview.png", 0.6, 1.3, 7.9, 5.6, "a1_img",
        "QP vs SOCP: total time, peak speed, peak acceleration, samples outside free space");
  stat(s, 8.8, 1.4, 3.9, 1.65, "24 % faster", "SOCP on the paper's Fig. 9 map: 49.5 s vs 65.4 s", C.accent3, "a2_s1");
  stat(s, 8.8, 3.25, 3.9, 1.65, "+152–230 %", "QP acceleration over the limit on the SLAM routes", C.accent2, "a3_s2");
  stat(s, 8.8, 5.1, 3.9, 1.65, "≤ 0.4 %", "SOCP worst overshoot, between its check points", C.accent1, "a4_s3");
  s.addNotes("Exact peaks over the whole curve, limits 0.5 m/s and 0.2 m/s². On the SLAM routes the SOCP takes 78–106 s (α 1.57–1.80) because it has to respect the acceleration limit.");
}
{
  const s = content("Part 2: Our additions");
  s.addText("RRT* + SOCP is fastest: 52.1 s on average, 20 % faster than the paper", { placeholder: "title" });
  image(s, "trajectory/path/results/rrt_star_socp/trajectories.png", 0.6, 1.3, 8.8, 5.6, "a1_img",
        "A* and RRT* waypoints, QP vs SOCP, on the Figure 9 map");
  stat(s, 9.7, 1.4, 3.0, 1.65, "65.4 s", "paper: A* + QP", C.accent5, "a2_r0");
  stat(s, 9.7, 3.25, 3.0, 1.65, "61.9 s", "RRT* + QP (mean of 20 seeds)", C.accent2, "a3_r1");
  stat(s, 9.7, 5.1, 3.0, 1.65, "52.1 s", "RRT* + SOCP (mean of 20 seeds; best 44.5 s)", C.accent3, "a4_r2");
  s.addNotes("RRT* plans in continuous space with a 0.3 m margin, then shortcuts and resamples. Both smoothers use collision-aware refinement. No trajectory enters an obstacle. Best seed (18): SOCP 44.5 s vs QP 61.5 s.");
}
{
  const s = content("Part 2: Our additions");
  s.addText("The SOCP beats the QP on 18 of 20 seeds; on the other 2 the QP breaks the limit", { placeholder: "title" });
  image(s, "trajectory/path/results/rrt_star_socp/seed_statistics.png", 0.6, 1.4, 12.1, 3.2, "a1_img",
        "Spread over 20 RRT* seeds of time, acceleration, speed and clearance");
  stat(s, 0.6, 5.0, 3.85, 1.75, "61.9 ± 0.3 s", "RRT* + QP total time", C.accent2, "a2_q");
  stat(s, 4.75, 5.0, 3.85, 1.75, "52.1 ± 7.6 s", "RRT* + SOCP total time", C.accent3, "a3_s");
  stat(s, 8.9, 5.0, 3.85, 1.75, "2 / 20", "seeds where the SOCP is slower: the QP's |a| there is 0.27–0.28", C.accent2, "a4_c");
  s.addNotes("Seeds 6 and 8: the SOCP takes 70–72 s against the QP's 62 s, because the QP's acceleration reaches 0.27–0.28 m/s² (limit 0.20). All 20 seeds are collision-free for both methods.");
}
{
  const s = content("Part 2: Our additions");
  s.addText("On the SLAM routes, the QP is fast only because it breaks the limit", { placeholder: "title" });
  image(s, "trajectory/evaluation/slam_B_middle_room/paths.png", 0.6, 1.3, 5.4, 5.6, "a1_img",
        "QP and SOCP trajectories on SLAM route B");
  const head = ["Route", "QP time", "QP peak |a|", "SOCP time", "SOCP peak |a|"].map((t) => ({ text: t, options: TABLE_HEAD }));
  const body = [["A, south-west", "50.0 s", "0.50", "78.5 s", "0.20"],
                ["B, middle", "58.8 s", "0.66", "105.7 s", "0.20"],
                ["C, south-east", "50.0 s", "0.51", "79.2 s", "0.20"]]
    .map((r) => r.map((t, j) => ({ text: t, options: { fontSize: 14, color: j === 2 ? HEX.accent2 : (j === 4 ? HEX.accent3 : HEX.dk1),
                                                       bold: j === 2 || j === 4, fill: { color: HEX.lt2 } } })));
  s.addTable([head, ...body], { x: 6.4, y: 1.5, w: 6.3, colW: [1.7, 1.1, 1.2, 1.1, 1.2], rowH: 0.55,
    border: { type: "solid", pt: 1, color: HEX.lt1 }, objectName: "a2_table", valign: "middle" });
  card(s, 6.4, 4.0, 6.3, 2.8, "a3_txt_bg");
  s.addText(bullets(["Limits 0.5 m/s and 0.2 m/s² (m/s² in the table)", "No sample leaves known free space for either method",
                     "Dense 0.2 m A* waypoints need α = 1.6–1.8: one tight spot slows the whole route"]),
    { x: 6.65, y: 4.15, w: 5.8, h: 2.5, fontSize: 15, color: C.text1, valign: "top", margin: 0, isTextBox: true,
      paraSpaceAfter: 8, objectName: "a3_txt" });
}
{
  const s = content("Part 2: Our additions");
  s.addText("On the SLAM map, RRT* waypoints halve the SOCP's time", { placeholder: "title" });
  image(s, "trajectory/slam/results/rrt_star_slam/B_middle_room_comparison.png", 0.6, 1.3, 12.1, 3.7, "a1_img",
        "Route B: RRT* + QP, RRT* + SOCP and Diagonal A* + SOCP, map, speed and acceleration");
  const head = ["Route", "A* + SOCP", "RRT* + QP", "RRT* + SOCP"].map((t) => ({ text: t, options: { ...TABLE_HEAD, fontSize: 13 } }));
  const body = [["A, south-west", "78.5 s", "47.1 s", "39.6 s"], ["B, middle", "105.7 s", "56.0 s", "48.9 s"],
                ["C, south-east", "79.2 s", "47.9 s", "42.7 s"]]
    .map((r) => r.map((t, j) => ({ text: t, options: { fontSize: 13, bold: j === 3, color: j === 3 ? HEX.accent3 : HEX.dk1,
                                                       fill: { color: HEX.lt2 } } })));
  s.addTable([head, ...body], { x: 0.6, y: 5.15, w: 7.0, colW: [2.2, 1.6, 1.6, 1.6], rowH: 0.36,
    border: { type: "solid", pt: 1, color: HEX.lt1 }, objectName: "a2_table", valign: "middle" });
  card(s, 7.9, 5.15, 4.8, 1.6, "a3_why_bg");
  s.addText("Mean of 10 RRT* seeds per route. RRT*: 12–16 waypoints up to 1 m apart, vs 45–57 grid cells 0.2 m apart for A*.",
    { x: 8.1, y: 5.2, w: 4.4, h: 1.5, fontSize: 14, color: C.text1, valign: "middle", margin: 0, isTextBox: true,
      objectName: "a3_why" });
  s.addNotes("Same start and goals as the Diagonal A* routes. RRT* keeps 0.3 m from anything not free on the SLAM map, then shortcuts and resamples. SOCP alpha drops from 1.6–1.8 to 0.80–0.97. Times are means of 10 seeds; the QP stays within the limits on RRT* paths too.");
}
{
  const s = content("Part 2: Our additions");
  s.addText("Honest check: a time-scaled QP gets within about 1 % of the SOCP", { placeholder: "title" });
  const head = ["Case (same time split)", "QP scaled by α", "SOCP"].map((t) => ({ text: t, options: TABLE_HEAD }));
  const body = [["Figure 9, A*", "50.1 s", "49.5 s"], ["SLAM route A", "79.4 s", "78.5 s"],
                ["SLAM route B", "106.7 s", "105.7 s"], ["SLAM route C", "80.1 s", "79.2 s"]]
    .map((r) => r.map((t, j) => ({ text: t, options: { fontSize: 15, bold: j === 2, color: j === 2 ? HEX.accent3 : HEX.dk1,
                                                       fill: { color: HEX.lt2 } } })));
  s.addTable([head, ...body], { x: 0.6, y: 1.6, w: 6.0, colW: [2.8, 1.7, 1.5], rowH: 0.6,
    border: { type: "solid", pt: 1, color: HEX.lt1 }, objectName: "a1_table", valign: "middle" });
  stepCard(s, 7.0, 1.6, 5.7, 2.35, 1, C.accent1, "Never slower",
    "The scaled QP is one of the shapes the SOCP can choose, so the SOCP's α is never larger.", "a2_c1");
  stepCard(s, 7.0, 4.25, 5.7, 2.55, 2, C.accent4, "Where SOCP really pays off",
    "Constraints that scaling cannot express: safety corridors, an arrival deadline, slower zones near obstacles.", "a3_c2");
  s.addText("Stretching time by α divides speed by α and acceleration by α².", {
    x: 0.6, y: 5.0, w: 6.0, h: 0.8, fontSize: 15, italic: true, color: C.accent1, margin: 0, isTextBox: true,
    objectName: "a1_note" });
}

// ================================================================= CLOSING
pres.addSection({ title: "Conclusions" });
{
  const s = pres.addSlide({ masterName: "CLOSING", sectionTitle: "Conclusions" });
  s.addText("Conclusions and next steps", { placeholder: "title" });
  const col = (x, head, items, color, name) => {
    s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y: 1.5, w: 5.9, h: 5.2, rectRadius: 0.12, objectName: name + "_bg",
      fill: { color: HEX.lt1, transparency: 90 }, line: { type: "none" } });
    s.addText(head, { x: x + 0.35, y: 1.7, w: 5.2, h: 0.6, fontSize: 22, bold: true, color, margin: 0, isTextBox: true,
      objectName: name + "_h", fontFace: THEME.headFontFace });
    s.addText(bullets(items), { x: x + 0.35, y: 2.45, w: 5.2, h: 4.0, fontSize: 16, color: C.background1,
      valign: "top", margin: 0, paraSpaceAfter: 12, isTextBox: true, objectName: name + "_t" });
  };
  col(0.6, "What we showed", [
    "The paper's A*, QP (Fig. 10) and DWA pipeline reproduce on its own maps",
    "The QP checks limits only at waypoints; on dense routes acceleration reaches 3.3× the limit",
    "The adaptive-time SOCP holds the limits everywhere and picks the shortest time",
    "RRT* + SOCP: 52.1 s mean (best 44.5 s) vs the paper's 65.4 s on Fig. 9",
    "On the SLAM map, RRT* + SOCP takes 40–49 s, half of A* + SOCP",
  ], C.accent4, "a1_done");
  col(6.85, "Next steps", [
    "Separate time scale per segment instead of one α",
    "Safety corridors in the SOCP to stop corner cutting on Fig. 9",
    "Run the SOCP trajectories in Gazebo with Nav2",
  ], C.accent6, "a2_next");
}

(async () => {
  await pres.writeFile({ fileName: OUT });
  await applyTheme(OUT, THEME);
  console.log("wrote", OUT);
})();
