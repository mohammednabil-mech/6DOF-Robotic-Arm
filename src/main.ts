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
import { h, rafThrottle, collapsiblePanel } from './components/dom';
import { Units } from './core/Units';
import { ReachMapView } from './visualization/ReachMap';
import { AppMode, FEATURES, ModeController } from './core/Modes';
import { gate } from './components/featureGate';
import { ModeSwitcher } from './components/ModeSwitcher';
import { ExercisesPanel } from './components/ExercisesPanel';
import { SingularityPanel } from './components/SingularityPanel';
import { ManipulabilityEllipsoid } from './visualization/SingularityViews';
import { CartesianPathView } from './visualization/CartesianPathView';
import { CartesianPanel } from './components/CartesianPanel';
import { ExerciseViews } from './visualization/ExerciseViews';
import { DHExercisePanel } from './components/DHExercisePanel';
import { ManipulationPanel } from './components/ManipulationPanel';
import { register } from './learning/ExerciseRegistry';

const $ = (id: string): HTMLElement => {
  const el = document.getElementById(id);
  if (!el) throw new Error(`#${id} missing in index.html`);
  return el;
};

const sim = new Simulation();
const view = new ViewState();
const units = new Units();
const readMode = (): AppMode => {
  try {
    const stored = localStorage.getItem('app-mode');
    return stored === 'advanced' || stored === 'learning' ? stored : 'basic';
  } catch {
    return 'basic';
  }
};
const modes = new ModeController(readMode());
let learningViewFlags: { frames: boolean; robotDims: boolean } | null = null;
let previousMode = modes.mode;
const saveLearningViewFlags = () => {
  learningViewFlags = { frames: view.get('frames'), robotDims: view.get('robotDims') };
  view.set('frames', false);
  view.set('robotDims', false);
};
if (modes.mode === 'learning') saveLearningViewFlags();
modes.on('change', ({ mode }) => {
  if (mode === 'learning' && previousMode !== 'learning') {
    saveLearningViewFlags();
  } else if (previousMode === 'learning' && mode !== 'learning') {
    if (learningViewFlags) {
      view.set('frames', learningViewFlags.frames);
      view.set('robotDims', learningViewFlags.robotDims);
    }
    learningViewFlags = null;
  }
  previousMode = mode;
  try { localStorage.setItem('app-mode', mode); } catch { /* storage may be unavailable */ }
});

// ---- 3D ----------------------------------------------------------------
const sceneView = new SceneView($('viewport'));
const environment = new EnvironmentModel(sim.config, sim.manipulation.getObjects());
const model = new RobotModel(sim.config);
const dimensions = new DimensionOverlay(sim.config, units);
const target = new TargetMarker(sim.config.target.defaultRadius, sim.config.visual.frameAxisLength);
const path = new PathLine();
const workspaceView = new WorkspaceView();
const reachMapView = new ReachMapView();
const singularityView = new ManipulabilityEllipsoid(sim.config.singularity);
const cartesianPathView = new CartesianPathView();
const exerciseViews = new ExerciseViews(sim.config.visual.frameAxisLength);
sceneView.setFloorHeight(sim.config.environment.table.height);
sceneView.zUp.add(
  environment.root, model.root, target.group, target.projection, path.line, workspaceView.root,
  dimensions.root, reachMapView.root, singularityView.root, cartesianPathView.root, exerciseViews.root,
);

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
  environment.rebuild(c, sim.manipulation.getObjects());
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
  if (f === 'ellipsoid') singularityView.setVisible(v, view.get('ellipsoidAngular'));
  if (f === 'ellipsoidAngular') singularityView.setVisible(view.get('ellipsoid'), v);
  if (f === 'cartesianPath') cartesianPathView.setVisible(v);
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
singularityView.setVisible(view.get('ellipsoid'), view.get('ellipsoidAngular'));
cartesianPathView.setVisible(view.get('cartesianPath'));
singularityView.setAnalysis(sim.singularity, sim.fk.position);
let cartesianComparison = false;
let cartesianSamples = false;
const syncCartesianPath = () => cartesianPathView.setPlan(
  sim.cartesianPlan,
  sim.config,
  cartesianComparison,
  cartesianSamples,
);
sim.on('cartesian', syncCartesianPath);
sim.on('config', syncCartesianPath);
syncCartesianPath();

sceneView.onFrame((dt) => {
  sim.tick(dt);
  environment.syncWorkObjects(
    sim.manipulation.getObjects(),
    sim.manipulation.getAttachedObjectId(),
    sim.manipulation.getAttachedObjectPosition(sim.fk.position),
  );
});
sceneView.start();
const viewControls = new ViewControls(sceneView, view);
$('viewport').append(viewControls.element);
const refreshSingularityView = rafThrottle(() => {
  const analysis = sim.singularity;
  singularityView.setAnalysis(analysis, sim.fk.position);
  viewControls.setSingularityStatus(analysis);
});
sim.on('joints', refreshSingularityView);
sim.on('config', refreshSingularityView);
refreshSingularityView();
viewControls.element.querySelectorAll<HTMLElement>('[data-feature-id]').forEach((element) => {
  const featureId = element.dataset.featureId;
  if (!featureId) throw new Error('View control is missing its feature id.');
  gate(element, featureId, modes);
});

// ---- panels --------------------------------------------------------------
const ik = new IKPanel(sim, units);
const targetPanel = new TargetPanel(sim, units, target, sceneView, ik);
const guidePanel = new GuidePanel(sim, units, () => targetPanel.targetRadius, () =>
  ik.element.scrollIntoView({ behavior: 'smooth', block: 'start' }));
const readTargetPos = (): [number, number, number] => [...sim.ikTarget.position] as [number, number, number];
$('mode-switcher').append(new ModeSwitcher(modes).element);
const environmentPanel = new EnvironmentPanel(sim, view);
const manipulationPanel = new ManipulationPanel(sim, units, (objectId) => environment.setSelectedWorkObject(objectId));
const robotPanel = new RobotPanel(sim);
const jointControls = new JointControls(sim);
register({
  id: 'dh-frame-assignment',
  title: 'DH Frame Assignment',
  summary: 'Assign standard-DH frames and verify them against the live robot function.',
  level: 'Beginner',
});
const exercisesPanel = new ExercisesPanel(modes);
const dhExercisePanel = new DHExercisePanel(sim, units, modes, exerciseViews);
const trajectoryPanel = new TrajectoryPanel(sim, () => sim.ikTarget);
const workspacePanel = new WorkspacePanel(sim, view, readTargetPos, units, (ws, plane, offset, thickness) =>
  workspaceView.setSlice(ws, plane, offset, thickness));
const tableReachMapPanel = new TableReachMapPanel(sim, units, view, reachMapView);
const singularityPanel = new SingularityPanel(sim, units);
const cartesianPanel = new CartesianPanel(sim, units, (comparison, samples) => {
  cartesianComparison = comparison;
  cartesianSamples = samples;
  syncCartesianPath();
});
// Wrap each component in a collapsible panel; gate the wrapper so feature visibility
// collapses the whole panel when a mode hides it.
const wrap = (title: string, element: HTMLElement, collapsed: boolean, featureId?: string) => {
  const panel = collapsiblePanel(title, element, collapsed);
  if (featureId) gate(panel, featureId, modes);
  return panel;
};
// A titled group of panels; the title hides when every panel in it is hidden by the current mode.
const group = (title: string, ...panels: HTMLElement[]): HTMLElement => {
  const element = h('div', { class: 'sidebar-group', role: 'group', 'aria-label': title },
    h('div', { class: 'sidebar-group-title' }, title), ...panels);
  const update = () => { element.hidden = panels.every((panel) => panel.hidden); };
  update();
  modes.on('change', update);
  return element;
};

// Joint Control stays focused on joint angles, limits, homing, reset, stop, and gripper controls.
$('left').append(
  wrap('Joint Control', jointControls.element, false, 'jointControls'),
);

// Simulation Tools, ordered by workflow: define the task, move the robot, configure the scene,
// analyse reachability, then the model reference.
$('right').append(
  group('Task',
    wrap('Target Ball', targetPanel.element, false, 'targetPanel'),
    wrap('Pick & Place', manipulationPanel.element, true, 'manipulationPanel')),
  group('Motion',
    wrap('Trajectory (joint space)', trajectoryPanel.element, true, 'trajectoryPanel'),
    wrap('Cartesian Motion', cartesianPanel.element, true, 'panel:cartesian')),
  group('Scene & safety',
    wrap('Environment & Collision', environmentPanel.element, true, 'environmentCard')),
  group('Analysis',
    wrap('Workspace (sampled)', workspacePanel.element, true, 'workspacePanel'),
    wrap('Table Reach Map', tableReachMapPanel.element, true, 'tableReachMapPanel')),
  group('Model',
    wrap('Robot Model & Assumptions', robotPanel.element, true, 'robotPanel')),
);

// Independent side-panel controls leave the 3D viewport in the page flow.
const layout = $('workspace-layout');
const leftPanel = $('left');
const rightPanel = $('right');
let leftPanelOpen = false;
let rightPanelOpen = false;
const leftPanelButton = h('button', {
  type: 'button', class: 'btn small panel-toggle', 'aria-controls': 'left', 'aria-expanded': 'false',
  title: 'Show or hide Joint Control', onclick: () => { leftPanelOpen = !leftPanelOpen; syncSidePanels(); },
}, 'Joint Control');
const rightPanelButton = h('button', {
  type: 'button', class: 'btn small panel-toggle', 'aria-controls': 'right', 'aria-expanded': 'false',
  title: 'Show or hide Simulation Tools', onclick: () => { rightPanelOpen = !rightPanelOpen; syncSidePanels(); },
}, 'Simulation Tools');
const syncSidePanels = (): void => {
  layout.classList.toggle('left-panel-hidden', !leftPanelOpen);
  layout.classList.toggle('right-panel-hidden', !rightPanelOpen);
  leftPanel.setAttribute('aria-hidden', String(!leftPanelOpen));
  rightPanel.setAttribute('aria-hidden', String(!rightPanelOpen));
  leftPanelButton.setAttribute('aria-expanded', String(leftPanelOpen));
  rightPanelButton.setAttribute('aria-expanded', String(rightPanelOpen));
  leftPanelButton.setAttribute('aria-pressed', String(leftPanelOpen));
  rightPanelButton.setAttribute('aria-pressed', String(rightPanelOpen));
};
syncSidePanels();
const panelToolbar = h('div', { class: 'toolbar-group panel-toolbar', role: 'group', 'aria-label': 'Side panels' },
  h('span', { class: 'toolbar-label' }, 'Panels'), leftPanelButton, rightPanelButton);
$('top-actions').insertBefore(panelToolbar, $('bottom-btn'));

// ---- bottom tabs ----------------------------------------------------------
const status = new StatusPanel(sim, $('status-pill'), units);
const tabs: Array<{ id: string; name: string; content: HTMLElement }> = [
  { id: 'tab:dhParameters', name: 'DH parameters', content: new DHTable(sim).element },
  { id: 'tab:matrices', name: 'Transformation matrices', content: new MatrixPanel(sim).element },
  { id: 'tab:calculations', name: 'Calculations & log', content: status.element },
  { id: 'ikPanel', name: 'Inverse kinematics', content: ik.element },
  { id: 'tab:ikGuide', name: 'IK Guide', content: guidePanel.element },
  { id: 'tab:motion', name: 'Motion', content: new MotionPanel(sim).element },
  { id: 'tab:singularity', name: 'Singularity', content: singularityPanel.element },
  { id: 'panel:exercises', name: 'Exercises', content: exercisesPanel.element },
  { id: 'panel:dhExercise', name: 'DH Exercise', content: dhExercisePanel.element },
];
const tabNav = $('tabs'), tabBody = $('tab-body');
const buttons: HTMLElement[] = [];
const tabPanels: HTMLElement[] = [];
let activeTab: number | null = null;
let userCollapsed = false;
const activateTab = (requested: number | null) => {
  const selected = requested !== null && modes.isVisible(FEATURES.find((rule) => rule.id === tabs[requested].id)!)
    ? requested
    : tabs.findIndex((tab) => modes.isVisible(FEATURES.find((rule) => rule.id === tab.id)!));
  activeTab = selected >= 0 ? selected : null;
  tabPanels.forEach((panel, index) => { panel.hidden = index !== activeTab; });
  buttons.forEach((button, index) => {
    const active = index === activeTab;
    button.classList.toggle('active', active);
    button.setAttribute('aria-selected', String(active));
    button.tabIndex = active ? 0 : -1;
  });
  const noVisibleTabs = activeTab === null;
  const bottomHidden = noVisibleTabs || userCollapsed;
  $('app').classList.toggle('bottom-collapsed', bottomHidden);
  $('bottom-btn').setAttribute('aria-expanded', String(!bottomHidden));
  $('bottom-btn').setAttribute('aria-pressed', String(!bottomHidden));
};
tabs.forEach((tab, i) => {
  const b = h('button', {
    class: 'tab',
    role: 'tab',
    'aria-selected': 'false',
    onclick: () => activateTab(i),
  }, tab.name);
  const panel = h('div', { class: 'tab-panel' }, tab.content);
  buttons.push(b);
  tabPanels.push(panel);
  tabNav.append(b);
  tabBody.append(panel);
  gate(b, tab.id, modes);
  gate(panel, tab.id, modes);
});
modes.on('change', () => activateTab(activeTab));
activateTab(0);
targetPanel.setGuideOpenHandler(() => activateTab(tabs.findIndex((tab) => tab.id === 'tab:ikGuide')));
const unitSelect = $('unit-select');
if (!(unitSelect instanceof HTMLSelectElement)) throw new Error('#unit-select must be a select element.');
unitSelect.addEventListener('change', () => units.setUnit(unitSelect.value === 'm' ? 'm' : 'mm'));
units.on('change', (settings) => { unitSelect.value = settings.unit; });
$('bottom-btn').addEventListener('click', () => {
  userCollapsed = !userCollapsed;
  activateTab(activeTab);
});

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
