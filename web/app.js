const ROSBRIDGE_URL = 'ws://localhost:9090';

const shelves = [
  { id: 'shelf_01', label: 'SHELF 01', x: 1.875, y: 0.579, status: 'full' },
  { id: 'shelf_02', label: 'SHELF 02', x: 1.875, y: -1.275, status: 'full' },
  { id: 'shelf_03', label: 'SHELF 03', x: 1.875, y: -3.075, status: 'wrong_item' },
  { id: 'shelf_04', label: 'SHELF 04', x: 1.875, y: -4.875, status: 'full' },
  { id: 'shelf_05', label: 'SHELF 05', x: 1.875, y: -6.775, status: 'empty' },
  { id: 'shelf_06', label: 'SHELF 06', x: 1.875, y: -8.675, status: 'full' }
];

const elements = {
  shelfGrid: document.getElementById('shelfGrid'),
  connectionIndicator: document.getElementById('connectionIndicator'),
  connectionEmoji: document.getElementById('connectionEmoji'),
  connectionText: document.getElementById('connectionText'),
  connectionStatus: document.getElementById('connectionStatus'),
  currentX: document.getElementById('currentX'),
  currentY: document.getElementById('currentY'),
  currentYaw: document.getElementById('currentYaw'),
  targetName: document.getElementById('targetName'),
  targetCoordinates: document.getElementById('targetCoordinates'),
  navStateChip: document.getElementById('navStateChip'),
  distanceToGoal: document.getElementById('distanceToGoal'),
  emergencyStopBtn: document.getElementById('emergencyStopBtn'),
  activityLog: document.getElementById('activityLog'),
  logCount: document.getElementById('logCount')
};

let ros;
let moveBaseClient;
let cancelTopic;
let currentGoal = null;
let currentGoalId = null;            // ROSLIB goal-id of the *currently
                                      //  intended* goal; nav state is
                                      //  driven by this entry in /move_base/status
let currentTarget = null;
let currentPose = null;
let reconnectTimer = null;
let logEntries = 0;
let lastMoveBaseStatus = null;
let subscriptionsReady = false;

// Most-recent QR payload per shelf_id. Stored as the *raw JSON string* so
// we can cheaply dedup identical re-scans without re-stringifying.
const lastScanPayload = {};

function formatNumber(value, digits = 2) {
  return Number.isFinite(value) ? value.toFixed(digits) : '--';
}

function formatTime() {
  return new Date().toLocaleTimeString('en-GB', { hour12: false });
}

function addLog(message, type = 'info') {
  const entry = document.createElement('div');
  entry.className = `log-entry ${type}`;

  const dot = document.createElement('span');
  dot.className = 'log-dot';
  dot.setAttribute('aria-hidden', 'true');

  const time = document.createElement('span');
  time.className = 'log-time';
  time.textContent = formatTime();

  const msg = document.createElement('span');
  msg.className = 'log-message';
  msg.textContent = message;

  entry.append(dot, time, msg);
  elements.activityLog.prepend(entry);
  logEntries += 1;
  elements.logCount.textContent = `${logEntries} event${logEntries === 1 ? '' : 's'}`;
}

function updateConnectionState(connected) {
  elements.connectionIndicator.classList.toggle('connected', connected);
  elements.connectionIndicator.classList.toggle('disconnected', !connected);
  elements.connectionEmoji.textContent = connected ? '🟢' : '🔴';
  elements.connectionText.textContent = connected ? 'connected' : 'disconnected';
  elements.connectionStatus.textContent = connected ? 'Connected' : 'Disconnected';
}

function setNavigationState(state) {
  const normalized = state.toLowerCase();
  elements.navStateChip.textContent = state;
  elements.navStateChip.className = `state-chip ${normalized}`;
}

function quaternionToYaw(orientation) {
  const { x, y, z, w } = orientation;
  const sinyCosp = 2 * (w * z + x * y);
  const cosyCosp = 1 - 2 * (y * y + z * z);
  return Math.atan2(sinyCosp, cosyCosp);
}

function updateCurrentPose(pose) {
  const yaw = quaternionToYaw(pose.orientation);
  currentPose = {
    x: pose.position.x,
    y: pose.position.y,
    yaw
  };

  elements.currentX.textContent = formatNumber(currentPose.x);
  elements.currentY.textContent = formatNumber(currentPose.y);
  elements.currentYaw.textContent = formatNumber(currentPose.yaw);
  updateDistanceToGoal();
}

function updateDistanceToGoal() {
  if (!currentPose || !currentTarget) {
    elements.distanceToGoal.textContent = '-- m';
    return;
  }

  const dx = currentPose.x - currentTarget.x;
  const dy = currentPose.y - currentTarget.y;
  const distance = Math.sqrt(dx * dx + dy * dy);
  elements.distanceToGoal.textContent = `${distance.toFixed(1)} m`;
}

function statusToState(statusCode) {
  const states = {
    0: 'PENDING',
    1: 'NAVIGATING',
    2: 'CANCELLED',
    3: 'SUCCEEDED',
    4: 'ABORTED',
    5: 'ABORTED',
    8: 'CANCELLED'
  };
  return states[statusCode] || 'IDLE';
}

function handleMoveBaseStatus(message) {
  if (!message.status_list) return;

  // Prefer the status of OUR current goal. /move_base/status contains
  // entries for every recent goal -- "latest in list" can keep pointing
  // at an old goal's terminal status while move_base is still processing
  // the new one, so picking by goal_id is necessary for clicks to
  // reliably reflect.
  let entry = null;
  if (currentGoalId) {
    entry = message.status_list.find(
      (s) => s.goal_id && s.goal_id.id === currentGoalId);
  }
  if (!entry && message.status_list.length > 0) {
    entry = message.status_list[message.status_list.length - 1];
  }
  if (!entry) return;

  if (entry.status === lastMoveBaseStatus) return;
  lastMoveBaseStatus = entry.status;
  const state = statusToState(entry.status);
  setNavigationState(state);

  if (!currentTarget) return;
  if (state === 'SUCCEEDED') {
    addLog(`✓ Arrived at ${currentTarget.label}`, 'success');
    currentGoalId = null;
  } else if (state === 'ABORTED') {
    addLog(`✕ Failed to reach ${currentTarget.label}`, 'error');
    currentGoalId = null;
  } else if (state === 'CANCELLED') {
    addLog(`◯ Cancelled ${currentTarget.label}`, 'info');
    currentGoalId = null;
  } else if (state === 'NAVIGATING') {
    addLog(`→ Navigating to ${currentTarget.label}`, 'info');
  }
}

function renderShelves() {
  elements.shelfGrid.innerHTML = '';

  shelves.forEach((shelf) => {
    const card = document.createElement('button');
    card.className = 'shelf-card';
    card.type = 'button';
    card.dataset.shelfId = shelf.id;
    const statusText = shelf.status.replace(/_/g, ' ');
    card.innerHTML = `
      <span class="status-badge ${shelf.status}">${statusText}</span>
      <p class="shelf-id">${shelf.label}</p>
      <div class="qr-scan" data-empty="true">
        <span class="qr-scan-header">QR · not scanned</span>
      </div>
      <div class="shelf-card-bottom">
        <p class="shelf-position">
          <span class="pos-icon" aria-hidden="true">◆</span>
          <span>${shelf.x.toFixed(2)}, ${shelf.y.toFixed(2)}</span>
        </p>
        <span class="shelf-go" aria-hidden="true">→</span>
      </div>
    `;
    card.addEventListener('click', () => sendNavigationGoal(shelf));
    elements.shelfGrid.appendChild(card);
  });
}

function escapeHtml(value) {
  return String(value).replace(/[&<>"']/g, (c) => ({
    '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'
  }[c]));
}

function handleQrDetected(message) {
  const raw = message.data;
  let payload;
  try {
    payload = JSON.parse(raw);
  } catch (e) {
    addLog(`QR decode parse error: ${raw}`, 'error');
    return;
  }
  const shelfId = payload && payload.shelf;
  if (!shelfId) return;

  // Dedup: same payload as last time for this shelf -> ignore (no flash, no
  // log spam, no re-render). The scanner publishes at ~2 Hz while in view.
  if (lastScanPayload[shelfId] === raw) return;
  lastScanPayload[shelfId] = raw;

  const card = document.querySelector(`.shelf-card[data-shelf-id="${shelfId}"]`);
  if (!card) return;
  const panel = card.querySelector('.qr-scan');
  if (!panel) return;

  const status = payload.status != null ? String(payload.status) : '--';
  const item   = payload.item   != null ? String(payload.item)   : '--';
  const count  = payload.count  != null ? String(payload.count)  : '--';
  const note   = payload.note   != null ? String(payload.note)   : '';
  const statusClass = status.toLowerCase().replace(/[^a-z0-9_]/g, '_');

  panel.dataset.empty = 'false';
  panel.innerHTML = `
    <span class="qr-scan-header">
      <span class="qr-check" aria-hidden="true">✓</span>
      <span>Scanned</span>
      <span class="qr-status ${escapeHtml(statusClass)}">${escapeHtml(status)}</span>
    </span>
    <div class="qr-scan-row">
      <span class="qr-key">Item</span><span class="qr-val">${escapeHtml(item)}</span>
    </div>
    <div class="qr-scan-row">
      <span class="qr-key">Count</span><span class="qr-val">${escapeHtml(count)}</span>
    </div>
    ${note ? `<div class="qr-scan-note">${escapeHtml(note)}</div>` : ''}
  `;

  // One-shot flash animation; remove the class after it ends so repeated
  // *distinct* scans of the same shelf re-trigger it.
  panel.classList.remove('qr-flash');
  // Force reflow so removing+adding the class re-runs the animation.
  void panel.offsetWidth;
  panel.classList.add('qr-flash');

  addLog(`✓ Scanned ${shelfId}: ${item} (${status}, ${count})`, 'success');
}

function selectShelfCard(shelfId) {
  document.querySelectorAll('.shelf-card').forEach((card) => {
    card.classList.toggle('selected', card.dataset.shelfId === shelfId);
  });
}

function sendNavigationGoal(shelf) {
  if (!moveBaseClient) {
    addLog('ROS action client is not ready', 'error');
    return;
  }

  // Always preempt whatever's currently in flight. Never gate the click on
  // a "busy" flag -- the user should be able to retarget at any time.
  // Detach the old goal's listeners so its terminal callback (PREEMPTED)
  // doesn't mis-update the UI for the new target.
  if (currentGoal) {
    try { currentGoal.cancel(); } catch (e) { /* ignore */ }
    try { currentGoal.removeAllListeners(); } catch (e) { /* ignore */ }
    currentGoal = null;
  }
  // Force handleMoveBaseStatus to react to the next status update for the
  // new goal even if its code happens to match the previous one (e.g.
  // ACTIVE following ACTIVE on a same-shelf re-click).
  lastMoveBaseStatus = null;

  currentTarget = shelf;
  selectShelfCard(shelf.id);
  elements.targetName.textContent = shelf.label;
  elements.targetCoordinates.textContent = `(${shelf.x.toFixed(2)}, ${shelf.y.toFixed(2)})`;
  updateDistanceToGoal();
  // Optimistic; handleMoveBaseStatus will confirm/replace once the action
  // server publishes the new goal's status.
  setNavigationState('NAVIGATING');
  addLog(`→ Heading to ${shelf.label} (${shelf.x.toFixed(2)}, ${shelf.y.toFixed(2)})`, 'info');

  currentGoal = new ROSLIB.Goal({
    actionClient: moveBaseClient,
    goalMessage: {
      target_pose: {
        header: { frame_id: 'map', stamp: { secs: 0, nsecs: 0 } },
        pose: {
          position: { x: shelf.x, y: shelf.y, z: 0 },
          orientation: { x: 0, y: 0, z: 0, w: 1 }
        }
      }
    }
  });

  // Deliberately NOT binding per-goal 'feedback' or 'result' handlers --
  // pose comes from /amcl_pose, state/arrival from /move_base/status.
  // The previous per-goal result handler unconditionally said
  // "SUCCEEDED / Arrived" even when the goal was preempted or aborted.

  currentGoal.send();
  currentGoalId = currentGoal.goalID;
}

function emergencyStop() {
  if (currentGoal) {
    try { currentGoal.cancel(); } catch (e) { /* ignore */ }
    try { currentGoal.removeAllListeners(); } catch (e) { /* ignore */ }
    currentGoal = null;
  }
  currentGoalId = null;
  lastMoveBaseStatus = null;

  if (cancelTopic) {
    cancelTopic.publish(new ROSLIB.Message({
      stamp: { secs: 0, nsecs: 0 },
      id: ''
    }));
  }

  setNavigationState('CANCELLED');
  addLog('❌ Mission cancelled by user', 'error');
}

function setupRosObjects() {
  moveBaseClient = new ROSLIB.ActionClient({
    ros,
    serverName: '/move_base',
    actionName: 'move_base_msgs/MoveBaseAction'
  });

  cancelTopic = new ROSLIB.Topic({
    ros,
    name: '/move_base/cancel',
    messageType: 'actionlib_msgs/GoalID'
  });

  if (subscriptionsReady) {
    return;
  }

  const amclPoseTopic = new ROSLIB.Topic({
    ros,
    name: '/amcl_pose',
    messageType: 'geometry_msgs/PoseWithCovarianceStamped'
  });

  amclPoseTopic.subscribe((message) => {
    updateCurrentPose(message.pose.pose);
  });

  const moveBaseStatusTopic = new ROSLIB.Topic({
    ros,
    name: '/move_base/status',
    messageType: 'actionlib_msgs/GoalStatusArray'
  });

  moveBaseStatusTopic.subscribe(handleMoveBaseStatus);

  const qrDetectedTopic = new ROSLIB.Topic({
    ros,
    name: '/inspection/qr_detected',
    messageType: 'std_msgs/String'
  });
  qrDetectedTopic.subscribe(handleQrDetected);

  subscriptionsReady = true;
}

function scheduleReconnect() {
  if (reconnectTimer) {
    return;
  }

  reconnectTimer = window.setTimeout(() => {
    reconnectTimer = null;
    addLog('Attempting ROS reconnect', 'info');
    connectRos();
  }, 2000);
}

function connectRos() {
  if (!ros) {
    ros = new ROSLIB.Ros({ url: ROSBRIDGE_URL });
  } else {
    try {
      ros.connect(ROSBRIDGE_URL);
    } catch (error) {
      scheduleReconnect();
    }
    return;
  }

  ros.on('connection', () => {
    updateConnectionState(true);
    setupRosObjects();
    addLog('ROS bridge connected', 'info');
  });

  ros.on('error', () => {
    updateConnectionState(false);
    addLog('ROS bridge connection error', 'error');
    scheduleReconnect();
  });

  ros.on('close', () => {
    updateConnectionState(false);
    addLog('ROS bridge disconnected', 'error');
    scheduleReconnect();
  });
}

document.addEventListener('DOMContentLoaded', () => {
  renderShelves();
  setNavigationState('IDLE');
  updateConnectionState(false);
  elements.emergencyStopBtn.addEventListener('click', emergencyStop);
  connectRos();
});
