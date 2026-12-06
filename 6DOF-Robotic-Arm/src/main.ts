import './styles/main.css';
import { Simulation } from './core/Simulation';
import { SceneView, Theme } from './visualization/Scene';
import { RobotModel } from './visualization/RobotModel';
import { PathLine, TargetMarker } from './visualization/Overlays';
import { WorkspaceView } from './visualization/Workspace';
import { EnvironmentModel } from './visualization/Environment';
import { DimensionOverlay } from './visualization/Dimensions';
import { JointControls } from './components/JointControls';
import { IKPanel } from './components/IKPanel';
import { DHTable } from './components/DHTable';
import { MatrixPanel } from './components/MatrixPanel';
import { StatusPanel } from './components/StatusPanel';
import { TrajectoryPanel } from './components/TrajectoryPanel';
import { WorkspacePanel } from './components/WorkspacePanel';
import { ViewControls } from './components/ViewControls';
import { RobotPanel } from './components/RobotPanel';
import { EnvironmentPanel } from './components/EnvironmentPanel';
import { TargetPanel } from './components/TargetPanel';
import { GuidePanel } from './components/GuidePanel';
import { TableReachMapPanel } from './components/TableReachMapPanel';
import { MotionPanel } from './components/MotionPanel';
import { ViewState } from './components/ViewState';
import { h, rafThrottle } from './components/dom';
import { Units } from './core/Units';
import { ReachMapView } from './visualization/ReachMap';

const $ = (id: string): HTMLElement => {
  const el = document.getElementById(id);
  if (!el) throw new Error(`#${id} missing in index.html`);
  return el;
};

const sim = new Simulation();
const view = new ViewState();
const units = new Units();

// ---- 3D ----------------------------------------------------------------
const sceneView = new SceneView($('viewport'));
const environment = new EnvironmentModel(sim.config);
const model = new RobotModel(sim.config);
const dimensions = new DimensionOverlay(sim.config, units);
const target = new TargetMarker(sim.config.target.defaultRadius, sim.config.visual.frameAxisLength);
const path = new PathLine();
const workspaceView = new WorkspaceView();
const reachMapView = new ReachMapView();
sceneView.setFloorHeight(sim.config.environment.table.height);
sceneView.zUp.add(environment.root, model.root, target.group, target.projection, path.line, workspaceView.root, dimensions.root, reachMapView.root);

const syncModel = () => model.setJointAngles(sim.q);
const syncGripper = () => model.setGripperOpening(sim.gripper);
const syncTarget = () => {
  target.setPose(sim.ikTarget.position, sim.ikTarget.rpy);
  target.setTcpPosition(sim.fk.position);
  target.setWorkspaceMembership(sim.checkTarget(sim.ikTarget.position)?.inside ?? null);
};
const syncPath = () => path.setPoints(sim.trajectoryPath());
const refreshTcpDimension = rafThrottle(() => dimensions.updateTcpHeight(sim.q));
syncModel(); syncGripper(); syncTarget(); syncPath(); dimensions.updateTcpHeight(sim.q);

sim.on('joints', () => { syncModel(); target.setTcpPosition(sim.fk.position); target.setWorkspaceMembership(sim.checkTarget(sim.ikTarget.position)?.inside ?? null); refreshTcpDimension(); });
sim.on('gripper', (opening) => model.setGripperOpening(opening));
sim.on('target', syncTarget);
units.on('change', () => dimensions.rebuild(sim.config));
sim.on('config', (c) => {
  model.rebuild(c);
  environment.rebuild(c);
  dimensions.rebuild(c);
  sceneView.setFloorHeight(c.environment.table.height);
  syncModel(); syncGripper(); syncPath(); dimensions.updateTcpHeight(sim.q);
});
sim.on('ik', (r) => target.setState(!r ? 'idle' : r.status === 'converged' ? 'ok' : 'fail'));
sim.on('collision', (hits) => model.setCollisionHighlight(hits.map((hit) => hit.jointIndex)));
sim.on('workspace', (ws) => {
  workspaceView.setSamples(ws);
  dimensions.setWorkspaceSamples(ws);
  target.setWorkspaceMembership(sim.checkTarget(sim.ikTarget.position)?.inside ?? null);
  if (!ws) {
    view.set('workspace', false);
    view.set('workspaceBox', false);
    view.set('workspaceDims', false);
    view.set('workspaceSlice', false);
    view.set('reachMap', false);
  }
});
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
  if (f === 'workspaceSlice') workspaceView.setSliceVisible(v);
  if (f === 'workspaceBox') dimensions.setWorkspaceBoxVisible(v);
  if (f === 'workspaceDims') dimensions.setWorkspaceDimsVisible(v);
  if (f === 'reachMap') reachMapView.setVisible(v);
  if (f === 'jointLimits') model.setJointLimitsVisible(v);
  if (f === 'table') environment.setTableVisible(v);
  if (f === 'tableDims') dimensions.setTableVisible(v);
  if (f === 'robotDims') dimensions.setRobotVisible(v);
});
model.setFramesVisible(view.get('frames'));
path.setVisible(view.get('path'));
target.setVisible(view.get('target'));
environment.setTableVisible(view.get('table'));
dimensions.setTableVisible(view.get('tableDims'));
dimensions.setRobotVisible(view.get('robotDims'));
workspaceView.setSliceVisible(view.get('workspaceSlice'));
dimensions.setWorkspaceBoxVisible(view.get('workspaceBox'));
dimensions.setWorkspaceDimsVisible(view.get('workspaceDims'));
reachMapView.setVisible(view.get('reachMap'));
model.setJointLimitsVisible(view.get('jointLimits'));

sceneView.onFrame((dt) => sim.tick(dt));
sceneView.start();
$('viewport').append(new ViewControls(sceneView, view).element);

// ---- panels --------------------------------------------------------------
const ik = new IKPanel(sim, units);
const targetPanel = new TargetPanel(sim, units, target, sceneView, ik);
const guidePanel = new GuidePanel(sim, units, () => targetPanel.targetRadius, () =>
  ik.element.scrollIntoView({ behavior: 'smooth', block: 'start' }));
const readTargetPos = (): [number, number, number] => [...sim.ikTarget.position] as [number, number, number];
$('left').append(new EnvironmentPanel(sim, view).element, new RobotPanel(sim).element, new JointControls(sim).element);
$('right').append(
  targetPanel.element,
  ik.element,
  new TrajectoryPanel(sim, () => sim.ikTarget).element,
  new WorkspacePanel(sim, view, readTargetPos, units, (ws, plane, offset, thickness) =>
    workspaceView.setSlice(ws, plane, offset, thickness)).element,
  new TableReachMapPanel(sim, units, view, reachMapView).element,
);

// ---- bottom tabs ----------------------------------------------------------
const status = new StatusPanel(sim, $('status-pill'), units);
const tabs: Array<[string, HTMLElement]> = [
  ['DH parameters', new DHTable(sim).element],
  ['Transformation matrices', new MatrixPanel(sim).element],
  ['Calculations & log', status.element],
  ['IK Guide', guidePanel.element],
  ['Motion', new MotionPanel(sim).element],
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
targetPanel.setGuideOpenHandler(() => show(tabs.length - 1));
const unitSelect = $('unit-select');
if (!(unitSelect instanceof HTMLSelectElement)) throw new Error('#unit-select must be a select element.');
unitSelect.addEventListener('change', () => units.setUnit(unitSelect.value === 'm' ? 'm' : 'mm'));
units.on('change', (settings) => { unitSelect.value = settings.unit; });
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
