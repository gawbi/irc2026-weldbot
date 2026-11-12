import {
  createSkeletonBox,
  fadeIn,
  prefersReducedMotion,
  removeStyles,
  Reveal,
  SKELETON_DELAY,
} from './skullet/index.mjs';

// First connection only: a missing camera must become an offline state,
// and routine live frames must never restart the loading animation.
const pending = new Map();
const stateFields = new Map();
const revealing = new Set();
const state = window.monitorLoading;
const timeoutMs = 2500;
let timeout = 0;
let stateDelay = 0;
let stateSettled = !state || typeof state.state !== 'boolean' || state.state;

const elapsed = () => performance.now() - (state?.startedAt ?? 0);
const cancelAnimations = element => {
  element.getAnimations({ subtree: true }).forEach(animation => animation.cancel());
};

function finish(role) {
  const entry = pending.get(role);
  if (!entry) return;
  for (const box of entry.boxes) {
    cancelAnimations(box);
    // createSkeletonBox retains the shared stylesheet once per box.
    removeStyles();
  }
  entry.overlay.remove();
  entry.host.removeAttribute('data-loading');
  entry.host.removeAttribute('aria-busy');
  pending.delete(role);
}

function ready(event) {
  finish(event.detail);
  disposeIfDone();
}

function disposeIfDone() {
  if (!pending.size && stateSettled && !revealing.size) dispose();
}

function dispose() {
  clearTimeout(timeout);
  clearTimeout(stateDelay);
  window.removeEventListener('monitor:camera-ready', ready);
  window.removeEventListener('monitor:state-ready', stateReady);
  window.removeEventListener('pagehide', pageHidden);
}

function cleanup(expired = false) {
  for (const role of pending.keys()) finish(role);
  finishState(false);
  for (const host of revealing) cancelAnimations(host);
  revealing.clear();
  if (expired) markStateMissing();
  dispose();
}

function pageHidden() {
  cleanup();
}

function markStateMissing() {
  // Never overwrite a real phase, including one received after the deadline.
  if (state?.state !== false) return;
  const label = document.querySelector('#chip-phase span');
  if (label) label.textContent = '상태 미수신';
}

function stateReady() {
  if (!state?.state) return;
  finishState(true);
  disposeIfDone();
}

function finishState(animate) {
  clearTimeout(stateDelay);
  stateSettled = true;
  for (const [host, entry] of stateFields) {
    // Destroy Ghost's observers/resize listener/queued measurements before
    // removing its private overlay. Original fields and handlers stay in place.
    entry.reveal?.destroy();
    cancelAnimations(entry.overlay);
    entry.overlay.remove();
    host.removeAttribute('data-state-loading');
    host.removeAttribute('aria-busy');
    if (animate && !prefersReducedMotion()) {
      revealing.add(host);
      // A short, single fade of the real field; no cloned values are shown.
      fadeIn(host, 'together').finally(() => {
        cancelAnimations(host);
        revealing.delete(host);
        disposeIfDone();
      });
    }
  }
  stateFields.clear();
}

function fieldSample(host) {
  const sample = host.cloneNode(true);
  for (const node of [sample, ...sample.querySelectorAll('*')]) {
    for (const { name } of [...node.attributes]) {
      if (name === 'id' || name === 'role' || name.startsWith('aria-')
          || name.startsWith('on') || name === 'data-state-loading') {
        node.removeAttribute(name);
      }
    }
  }
  sample.setAttribute('aria-hidden', 'true');
  sample.inert = true;
  sample.style.margin = '0';
  sample.style.width = '100%';
  sample.style.boxSizing = 'border-box';
  return sample;
}

function startStateLoading() {
  if (stateSettled || state?.state || elapsed() >= timeoutMs) return;
  try {
    for (const host of document.querySelectorAll('.timer, .run-status')) {
      // Only these passive fields are sampled: controls and interlocks remain
      // visible, disabled/enabled by the real application state as usual.
      const sample = fieldSample(host);
      const overlay = document.createElement('div');
      overlay.className = 'state-loading';
      overlay.setAttribute('aria-hidden', 'true');
      overlay.inert = true;
      host.append(overlay);
      const entry = { overlay, reveal: null };
      stateFields.set(host, entry);
      entry.reveal = new Reveal(overlay, { reveal: 'together' });
      entry.reveal.load(sample);
      host.setAttribute('data-state-loading', 'true');
      host.setAttribute('aria-busy', 'true');
    }
  } catch (error) {
    // A cosmetic loader must never leave the real status fields hidden.
    finishState(false);
    markStateMissing();
    disposeIfDone();
    console.warn('State loading preview unavailable:', error);
  }
}

for (const [role, label] of [['top', '상단'], ['wrist', '손목']]) {
  // The inline WebSocket handler can receive a frame before this module loads.
  if (!state || state[role] || elapsed() >= timeoutMs) continue;
  const host = document.getElementById(`${role}-screen`)?.parentElement;
  if (!host) continue;
  const overlay = document.createElement('div');
  overlay.className = 'camera-loading';
  overlay.dataset.role = role;
  const announcement = document.createElement('span');
  announcement.className = 'sr-only';
  announcement.setAttribute('role', 'status');
  announcement.textContent = `${label} 카메라 영상을 불러오는 중`;
  overlay.append(announcement);
  host.append(overlay);
  host.setAttribute('data-loading', 'true');
  host.setAttribute('aria-busy', 'true');

  const boxes = [
    createSkeletonBox({ width: '100%', height: '100%', radius: '8px' }),
    createSkeletonBox({ width: '34%', height: '10px', radius: '4px' }),
    createSkeletonBox({ width: '56%', height: '7px', radius: '4px' }),
  ];
  for (const box of boxes) {
    box.setAttribute('aria-hidden', 'true');
    overlay.append(box);
  }
  pending.set(role, { host, overlay, boxes });
}

window.addEventListener('monitor:camera-ready', ready);
window.addEventListener('monitor:state-ready', stateReady);
window.addEventListener('pagehide', pageHidden);
timeout = setTimeout(() => cleanup(true), Math.max(0, timeoutMs - elapsed()));
if (!stateSettled) {
  // 150 ms in Skullet 0.0.3: fast state responses skip the skeleton entirely.
  stateDelay = setTimeout(startStateLoading, Math.max(0, SKELETON_DELAY - elapsed()));
}
if (elapsed() >= timeoutMs) cleanup(true);
else disposeIfDone();
