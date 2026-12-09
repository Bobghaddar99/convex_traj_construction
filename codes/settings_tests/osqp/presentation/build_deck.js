// QP solver-settings deck: OSQP accuracy (eps) and step cap (max_iter) on the minimum-snap QP.
// Numbers come from data.json (make_data.py, from ../summary.csv); figures from ../ (run_osqp_tests.py).
//   python make_data.py && node build_deck.js qp_solver_settings.pptx
const pptxgen = require("pptxgenjs");
const path = require("path");
const fs = require("fs");
const { applyTheme } = require("/home/ibrahim/.claude/skills/synced/ad526996-1553-48d0-94a7-a3806a2c90f3_1d23afc3-d6a1-4fed-9f1f-c59985e20981/pptx/scripts/apply_theme.js");

const HERE = __dirname;
const FIGS = path.dirname(HERE);
const OUT = process.argv[2] || path.join(HERE, "qp_solver_settings.pptx");
const D = JSON.parse(fs.readFileSync(path.join(HERE, "data.json"), "utf8"));

const THEME = {   // the same theme as presentation/OTPWR_reproduction_and_extensions.pptx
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
pres.title = "QP solver settings: OSQP accuracy and step cap";
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };
const C = pres.SchemeColor;
const FOOT = "OTPWR · QP solver settings (OSQP)";

// ----------------------------------------------------------------- layouts
pres.defineSlideMaster({
  title: "TITLE", background: { color: C.text2 },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: 0.8, y: 1.7, w: 11.7, h: 2.2,
        fontFace: THEME.headFontFace, fontSize: 42, bold: true, color: C.background1, valign: "bottom", align: "left" },
        text: "Title" } },
    { placeholder: { options: { name: "body", type: "body", x: 0.8, y: 4.15, w: 11.2, h: 1.6,
        fontSize: 20, color: C.accent6, valign: "top" }, text: "Subtitle" } },
  ],
});
pres.defineSlideMaster({
  title: "CONTENT", background: { color: C.background1 },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: 0.6, y: 0.25, w: 12.1, h: 1.0,
        fontFace: THEME.headFontFace, fontSize: 28, bold: true, color: C.text2, valign: "middle", align: "left" },
        text: "Title" } },
    { text: { text: FOOT, options: { x: 0.6, y: 7.05, w: 6, h: 0.3, fontSize: 10, color: C.accent5, margin: 0 } } },
  ],
  slideNumber: { x: 12.3, y: 7.05, w: 0.5, h: 0.3, fontSize: 10, color: C.accent5, align: "right" },
});
pres.defineSlideMaster({
  title: "CLOSING", background: { color: C.text2 },
  objects: [
    { placeholder: { options: { name: "title", type: "title", x: 0.6, y: 0.3, w: 12.1, h: 0.95,
        fontFace: THEME.headFontFace, fontSize: 30, bold: true, color: C.background1, valign: "middle", align: "left" },
        text: "Title" } },
  ],
  slideNumber: { x: 12.3, y: 7.05, w: 0.5, h: 0.3, fontSize: 10, color: C.accent6, align: "right" },
});

// ----------------------------------------------------------------- helpers
function image(slide, file, x, y, w, h, name, alt) {
  const [pw, ph] = D.images[file];
  const s = Math.min(w / pw, h / ph), iw = pw * s, ih = ph * s;
  slide.addImage({ path: path.join(FIGS, file), x: x + (w - iw) / 2, y: y + (h - ih) / 2, w: iw, h: ih,
                   objectName: name, altText: alt });
}
function card(slide, x, y, w, h, name, fill = C.background2) {
  slide.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y, w, h, rectRadius: 0.08, fill: { color: fill },
                                                  line: { type: "none" }, objectName: name });
}
function stat(slide, x, y, w, big, label, color, name) {
  slide.addText(big, { x, y, w, h: 0.95, fontSize: 40, bold: true, color, fontFace: THEME.headFontFace,
                       valign: "bottom", margin: 0, isTextBox: true, objectName: name + "_num" });
  slide.addText(label, { x, y: y + 1.0, w, h: 0.75, fontSize: 14, color: C.text1, valign: "top", margin: 0,
                         isTextBox: true, objectName: name + "_lbl" });
}
function badge(slide, x, y, n, color, name) {
  slide.addShape(pres.shapes.OVAL, { x, y, w: 0.55, h: 0.55, fill: { color }, line: { type: "none" }, objectName: name + "_c" });
  slide.addText(String(n), { x, y, w: 0.55, h: 0.55, fontSize: 20, bold: true, color: C.background1, align: "center",
                             valign: "middle", margin: 0, isTextBox: true, objectName: name + "_n" });
}
function note(slide, text, name, y = 6.35) {
  slide.addText(text, { x: 0.6, y, w: 12.1, h: 0.55, fontSize: 16, italic: true, color: C.accent1, margin: 0,
                        isTextBox: true, objectName: name });
}
const fmtEps = (e) => e.toExponential(0).replace("e-", "e−");
const steps = (n) => (n >= 1000 ? `${Math.round(n / 1000)}k` : String(n));
const cfg = (name) => D.configs.find((c) => c.name === name);
const house = D.cases.filter((c) => c.part === "house");
const pathCases = D.cases.filter((c) => c.part === "path");
const ref = cfg(D.reference);
const fastest = D.configs.reduce((a, b) => (a.house.ms_mean < b.house.ms_mean ? a : b));

// ----------------------------------------------------------------- 1. title
let s = pres.addSlide({ masterName: "TITLE" });
s.addText("Does OSQP's accuracy change the QP's trajectory?", { placeholder: "title" });
s.addText(`The paper's minimum-snap QP, solved with ${D.configs.length} OSQP settings on ${D.cases.length} cases: ` +
          `a random grid map (${pathCases.length} planners) and the TurtleBot3 house SLAM map (${house.length} routes)`,
          { placeholder: "body" });
s.addNotes("The paper solves its QP with OSQP but gives no solver settings. We test whether OSQP's accuracy and step " +
           "limit change the resulting trajectory, its speed and acceleration, and its limit violations.");

// ----------------------------------------------------------------- 2. what was tested
s = pres.addSlide({ masterName: "CONTENT" });
s.addText("The paper names OSQP but gives no settings, so we varied them", { placeholder: "title" });
card(s, 0.6, 1.45, 5.3, 4.65, "qp_card");
s.addText("The QP (unchanged)", { x: 0.9, y: 1.65, w: 4.8, h: 0.5, fontSize: 20, bold: true, color: C.text2,
                                  margin: 0, isTextBox: true, objectName: "qp_head" });
s.addText([
  { text: "5th-order polynomial per segment, minimum snap", options: { bullet: true, breakLine: true } },
  { text: "Passes every waypoint, starts and stops at rest", options: { bullet: true, breakLine: true } },
  { text: "|vx|,|vy| ≤ 0.5 m/s and |ax|,|ay| ≤ 0.2 m/s² at the waypoints only", options: { bullet: true, breakLine: true } },
  { text: "Segment time = length / 0.2 m/s", options: { bullet: true, breakLine: true } },
  { text: "Solved with OSQP alone: its result kept even when it stops at its step cap", options: { bullet: true } },
], { x: 0.9, y: 2.25, w: 4.8, h: 3.7, fontSize: 15, color: C.text1, paraSpaceAfter: 8, valign: "top",
     margin: 0, isTextBox: true, objectName: "qp_list" });
const head = { bold: true, color: HEX.lt1, fill: { color: HEX.dk2 }, fontSize: 14, valign: "middle" };
const rows = [[{ text: "Setting", options: head }, { text: "Accuracy ε", options: head },
               { text: "Step cap", options: head }, { text: "Note", options: head }]];
D.configs.forEach((c, i) => {
  const isRef = c.name === D.reference;
  const o = { fontSize: 14, color: HEX.dk1, fill: { color: i % 2 ? "FFFFFF" : HEX.lt2 }, bold: isRef, valign: "middle" };
  rows.push([{ text: String(i + 1), options: o }, { text: fmtEps(c.eps), options: o },
             { text: c.max_iter.toLocaleString("en-US"), options: o },
             { text: isRef ? "reference (most accurate)" : c.note, options: o }]);
});
s.addTable(rows, { x: 6.25, y: 1.45, w: 6.45, colW: [1.2, 1.4, 1.3, 2.55], rowH: 0.46,
                   border: { type: "solid", pt: 0.5, color: "FFFFFF" }, objectName: "settings_table" });
note(s, `Run on all 5 planners of a random 10 × 10 m grid map, and on Diagonal A* and RRT* to three rooms of the ` +
        `house SLAM map: ${D.cases.length} cases × ${D.configs.length} settings.`, "cases_note");
s.addNotes("Settings 1 and 2 are OSQP's own defaults and cvxpy's defaults; the 1e-9 runs ask for far more accuracy. " +
           "Setting 4 (1e-9, 400000 steps) is the most accurate and is the reference every path is compared with.");

// ----------------------------------------------------------------- 3. same trajectory
s = pres.addSlide({ masterName: "CONTENT" });
s.addText("Every converged setting gives the same trajectory", { placeholder: "title" });
const sub = D.max_dev_converged_um < 1 ? "< 1 µm" : `${D.max_dev_converged_um} µm`;
card(s, 0.6, 1.45, 3.9, 4.65, "stat_card");
stat(s, 0.9, 1.6, 3.4, sub, "largest distance between any converged setting and the reference path", C.accent1, "st_dev");
stat(s, 0.9, 3.15, 3.4, `${D.cases.length} cases`, "random map and house; every planner and room", C.text2, "st_cases");
stat(s, 0.9, 4.6, 3.4, `${D.configs.length} settings`, "ε from 1e−3 to 1e−9, step cap from 500 to 400k", C.text2, "st_cfg");
image(s, "paths_house_rrt_B.png", 4.8, 1.4, 7.9, 4.8, "fig_same", "House route B with RRT*: the paths, speeds and " +
      "accelerations of every OSQP setting lie on top of each other");
note(s, "House, RRT* to room B: all paths, speeds and accelerations lie on top of each other.", "same_note");
s.addNotes("The QP's cost is strictly convex, so it has exactly one optimum; every setting that converges finds it.");

// ----------------------------------------------------------------- 4. work, not result
s = pres.addSlide({ masterName: "CONTENT" });
s.addText("Higher accuracy only costs OSQP steps and time", { placeholder: "title" });
const labels = D.configs.map((c) => `${fmtEps(c.eps)} / ${steps(c.max_iter)}`);
const axisStyle = { catAxisLabelColor: HEX.accent5, valAxisLabelColor: HEX.accent5, catAxisLabelFontSize: 12,
                    valAxisLabelFontSize: 11, catAxisLabelFontFace: "+mn-lt", valAxisLabelFontFace: "+mn-lt",
                    dataLabelFontFace: "+mn-lt", titleFontFace: "+mn-lt", dataLabelFontSize: 11,
                    dataLabelColor: HEX.dk1, valGridLine: { color: "D5E1E3", size: 0.75 }, catGridLine: { style: "none" },
                    showLegend: false, titleColor: HEX.dk2, titleFontSize: 15, showTitle: true, showValue: true,
                    dataLabelPosition: "outEnd", barDir: "bar" };
s.addChart(pres.charts.BAR, [{ name: "OSQP steps", labels, values: D.configs.map((c) => c.house.steps_max) }],
           { x: 0.6, y: 1.4, w: 6.0, h: 4.8, ...axisStyle, chartColors: [HEX.accent1],
             title: "House: OSQP steps (worst route)", valAxisLogScaleBase: 10, dataLabelFormatCode: "#,##0",
             objectName: "chart_steps" });
s.addChart(pres.charts.BAR, [{ name: "ms", labels, values: D.configs.map((c) => c.house.ms_mean) }],
           { x: 6.75, y: 1.4, w: 6.0, h: 4.8, ...axisStyle, chartColors: [HEX.accent2],
             title: "House: mean solve time per route (ms)", dataLabelFormatCode: "#,##0", objectName: "chart_ms" });
note(s, `Same trajectories, but ε 1e−9 with 400k steps spends up to ${steps(ref.house.steps_max)} steps ` +
        `(${Math.round(ref.house.ms_mean)} ms per route on average); ε 1e−3 needs at most ${cfg(D.configs[0].name).house.steps_max}.`,
     "work_note");
s.addNotes("Bars: worst-case OSQP steps over the six house routes (log scale) and mean solve time. On three house routes " +
           "OSQP at 1e-9 runs to its 400000-step cap without reaching that accuracy, which is where the time goes.");

// ----------------------------------------------------------------- 5. path map
s = pres.addSlide({ masterName: "CONTENT" });
s.addText("Random grid map: smooth and within the limits, for every setting", { placeholder: "title" });
image(s, "paths_path_diagonal.png", 0.6, 1.35, 12.1, 4.9, "fig_path", "Random grid map with Diagonal A* waypoints: " +
      "path, speed and acceleration of every OSQP setting, all within the limits");
const pathAcc = Math.max(...pathCases.map((c) => c.peak_acc));
note(s, `1 m cells give segments of 5 s or more: peak |a| at most ${pathAcc.toFixed(3)} m/s² (limit 0.2) on all ` +
        `${pathCases.length} planners, with every setting.`, "path_note");
s.addNotes("Diagonal A* on the random map. The settings converge in a few hundred to about two thousand OSQP steps.");

// ----------------------------------------------------------------- 6. house breaks
s = pres.addSlide({ masterName: "CONTENT" });
s.addText("House: the QP breaks |a| on grid routes, with every setting", { placeholder: "title" });
image(s, "paths_house_diagonal_B.png", 0.6, 1.35, 8.1, 4.95, "fig_house", "House route B with Diagonal A*: " +
      "red marks where the acceleration limit is broken, at the same places for every OSQP setting");
const th = { bold: true, color: HEX.lt1, fill: { color: HEX.dk2 }, fontSize: 13, valign: "middle" };
const brows = [[{ text: "Route", options: th }, { text: "Peak |a|", options: th }, { text: "Over", options: th }]];
house.forEach((c, i) => {
  const o = { fontSize: 13, color: c.breaks ? HEX.accent2 : HEX.dk1, bold: c.breaks,
              fill: { color: i % 2 ? "FFFFFF" : HEX.lt2 }, valign: "middle" };
  const short = (c.method.startsWith("Diagonal") ? "Diag. A*" : c.method) + ", " + c.goal.split("_")[0];
  brows.push([{ text: short, options: o }, { text: c.peak_acc.toFixed(2), options: o },
              { text: c.breaks ? `+${Math.round(100 * (c.peak_acc / 0.2 - 1))}%` : "—", options: o }]);
});
s.addTable(brows, { x: 8.95, y: 1.45, w: 3.75, colW: [1.45, 1.25, 1.05], rowH: 0.42,
                    border: { type: "solid", pt: 0.5, color: "FFFFFF" }, objectName: "break_table" });
s.addText("Grid waypoints 0.2 m apart: 1 s per segment, zig-zag corners. RRT* waypoints up to 1 m apart stay within.",
          { x: 8.95, y: 4.65, w: 3.75, h: 1.4, fontSize: 14, color: C.text1, valign: "top", margin: 0, isTextBox: true,
            objectName: "break_text" });
note(s, "The limit is only checked per axis at the waypoints: a more accurate solver cannot see the peaks between them.",
     "break_note", 6.45);
s.addNotes("Red marks: where |a| exceeds 0.2 m/s². Every OSQP setting gives the same curve, so the same breaks.");

// ----------------------------------------------------------------- 7. why
s = pres.addSlide({ masterName: "CONTENT" });
s.addText("Why the settings cannot change the result", { placeholder: "title" });
const capped = cfg(D.configs.find((c) => c.max_iter === 500)?.name || D.configs[0].name);
[["One exact answer", "The snap cost is strictly convex: the QP has a single optimum. A solver that finishes finds it.", C.accent1],
 ["ε is only a stopping rule", "Accuracy and step cap decide when OSQP stops, not what problem it solves.", C.accent3],
 ["Polishing closes the gap", "cvxpy's final OSQP polish solves the active constraints exactly: ε 1e−3 lands within 1 µm.", C.accent4],
].forEach(([h, b, color], i) => {
  const x = 0.6 + i * 4.1;
  card(s, x, 1.5, 3.85, 3.6, `why${i}_card`);
  badge(s, x + 0.3, 1.8, i + 1, color, `why${i}`);
  s.addText(h, { x: x + 0.3, y: 2.55, w: 3.3, h: 0.6, fontSize: 18, bold: true, color: C.text2, margin: 0,
                 isTextBox: true, objectName: `why${i}_head` });
  s.addText(b, { x: x + 0.3, y: 3.2, w: 3.3, h: 1.75, fontSize: 15, color: C.text1, valign: "top", margin: 0,
                 isTextBox: true, objectName: `why${i}_body` });
});
card(s, 0.6, 5.35, 12.1, 0.95, "caveat_card", C.background1);
s.addText(`Only an extreme cap fails: ε 1e−9 with ${capped.max_iter} steps stops early and drifts up to ` +
          `${(Math.max(capped.path.dev_max_um, capped.house.dev_max_um) / 1000).toFixed(1)} mm from the reference.`,
          { x: 0.9, y: 5.45, w: 11.5, h: 0.75, fontSize: 16, color: C.accent2, valign: "middle", margin: 0,
            isTextBox: true, objectName: "caveat_text" });
s.addNotes("This is the difference from the SOCP tests, where the number of sample points changes the problem itself.");

// ----------------------------------------------------------------- 8. takeaways
s = pres.addSlide({ masterName: "CLOSING" });
s.addText("Takeaways", { placeholder: "title" });
[["Use OSQP's defaults", `ε 1e−3 with 4,000 steps is now the default at the top of qp_any_map.py and qp_house.py: ` +
   `same trajectory, ${Math.round(ref.house.ms_mean / cfg(D.configs[0].name).house.ms_mean)}× less solve time on the house.`],
 ["The solver is not the problem", "Limit breaks come from the QP's formulation (per axis, at waypoints only), " +
   "so no OSQP setting removes them."],
 ["Hence the SOCP", "True ‖v‖ and ‖a‖ limits along every segment, and the fastest time scale that keeps them."],
].forEach(([h, b], i) => {
  const y = 1.55 + i * 1.75;
  s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x: 0.6, y, w: 12.1, h: 1.5, rectRadius: 0.08,
                                              fill: { color: C.background1, transparency: 88 }, line: { type: "none" },
                                              objectName: `take${i}_card` });
  badge(s, 0.9, y + 0.47, i + 1, C.accent4, `take${i}`);
  s.addText(h, { x: 1.75, y: y + 0.15, w: 10.7, h: 0.55, fontSize: 20, bold: true, color: C.background1, margin: 0,
                 isTextBox: true, objectName: `take${i}_head` });
  s.addText(b, { x: 1.75, y: y + 0.7, w: 10.7, h: 0.7, fontSize: 16, color: C.accent6, valign: "top", margin: 0,
                 isTextBox: true, objectName: `take${i}_body` });
});
s.addNotes("Next: the same test for the SOCP, where sample points and the bisection tolerance do change the trajectory.");

(async () => {
  await pres.writeFile({ fileName: OUT });
  await applyTheme(OUT, THEME);
  console.log("written", OUT);
})();
