import './styles/main.css';
import { Simulation } from './core/Simulation';
import { SceneView, Theme } from './visualization/Scene';
import { RobotModel } from './visualization/RobotModel';
import { PathLine, TargetMarker } from './visualization/Overlays';
import { WorkspaceView } from './visualization/Workspace';
import { JointControls } from './components/JointControls';
import { IKPanel } from './components/IKPanel';
import { DHTable } from './components/DHTable';
import { MatrixPanel } from './components/MatrixPanel';
import { StatusPanel } from './components/StatusPanel';
import { TrajectoryPanel } from './components/TrajectoryPanel';
import { WorkspacePanel } from './components/WorkspacePanel';
import { ViewControls } from './components/ViewControls';
import { RobotPanel } from './components/RobotPanel';
import { ViewState } from './components/ViewState';
import { h } from './components/dom';

const $ = (id: string): HTMLElement => {
  const el = document.getElementById(id);
  if (!el) throw new Error(`#${id} missing in index.html`);
  return el;
};

const sim = new Simulation();
const view = new ViewState();

// ---- 3D ----------------------------------------------------------------
const sceneView = new SceneView($('viewport'));
const model = new RobotModel(sim.config);
const target = new TargetMarker();
const path = new PathLine();
const workspaceView = new WorkspaceView();
sceneView.zUp.add(model.root, target.group, path.line, workspaceView.points);

const syncModel = () => model.setJointAngles(sim.q);
const syncGripper = () => model.setGripperOpening(sim.gripper);
const syncTarget = () => target.setPose(sim.ikTarget.position, sim.ikTarget.rpy);
const syncPath = () => path.setPoints(sim.trajectoryPath());
syncModel(); syncGripper(); syncTarget(); syncPath();

sim.on('joints', syncModel);
sim.on('gripper', (opening) => model.setGripperOpening(opening));
sim.on('target', syncTarget);
sim.on('config', (c) => { model.rebuild(c); syncModel(); syncGripper(); syncPath(); });
sim.on('ik', (r) => target.setState(!r ? 'idle' : r.status === 'converged' ? 'ok' : 'fail'));
sim.on('workspace', (ws) => workspaceView.setSamples(ws));
let lastWp = '';
sim.on('trajectory', () => {
  const key = sim.planner.waypoints.map((w) => w.q.join(',')).join('|') + sim.planner.easing + sim.planner.segmentDuration;
  if (key !== lastWp) { lastWp = key; syncPath(); }
});

view.onChange((f, v) => {
  if (f === 'frames') model.setFramesVisible(v);
  if (f === 'path') path.setVisible(v);
  if (f === 'target') target.setVisible(v);
  if (f === 'workspace') workspaceView.setVisible(v);
});
model.setFramesVisible(view.get('frames'));
path.setVisible(view.get('path'));
target.setVisible(view.get('target'));

sceneView.onFrame((dt) => sim.tick(dt));
sceneView.start();
$('viewport').append(new ViewControls(sceneView, view).element);

// ---- panels --------------------------------------------------------------
const ik = new IKPanel(sim);
const readTargetPos = (): [number, number, number] => [...sim.ikTarget.position] as [number, number, number];
$('left').append(new RobotPanel(sim).element, new JointControls(sim).element);
$('right').append(
  ik.element,
  new TrajectoryPanel(sim, () => sim.ikTarget).element,
  new WorkspacePanel(sim, view, readTargetPos).element,
);

// ---- bottom tabs ----------------------------------------------------------
const status = new StatusPanel(sim, $('status-pill'));
const tabs: Array<[string, HTMLElement]> = [
  ['DH parameters', new DHTable(sim).element],
  ['Transformation matrices', new MatrixPanel(sim).element],
  ['Calculations & log', status.element],
];
const tabNav = $('tabs'), tabBody = $('tab-body');
const buttons: HTMLElement[] = [];
const show = (i: number) => {
  tabBody.replaceChildren(tabs[i][1]);
  buttons.forEach((b, k) => b.classList.toggle('active', k === i));
};
tabs.forEach(([name], i) => {
  const b = h('button', { class: 'tab', onclick: () => show(i) }, name);
  buttons.push(b); tabNav.append(b);
});
show(0);
$('bottom-btn').addEventListener('click', () => $('app').classList.toggle('bottom-collapsed'));

// ---- theme ------------------------------------------------------------------
const themeBtn = $('theme-btn');
const applyTheme = (t: Theme) => {
  document.documentElement.dataset.theme = t;
  sceneView.setTheme(t);
  themeBtn.textContent = t === 'dark' ? '☀ Light' : '☾ Dark';
  try { localStorage.setItem('theme', t); } catch { /* storage may be unavailable */ }
};
let initial: Theme = 'light';
try { if (localStorage.getItem('theme') === 'dark') initial = 'dark'; } catch { /* ignore */ }
applyTheme(initial);
themeBtn.addEventListener('click', () => applyTheme(document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark'));

sim.log('info', 'Simulator ready. Standard DH convention; units: m, deg (UI) / rad (internal).');
