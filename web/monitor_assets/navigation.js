// Presentation-only navigation. Camera streams and guarded controls stay connected.
const $ = selector => document.querySelector(selector);
const shell = $('.app-shell');
const details = $('#monitor-details');
const links = [...document.querySelectorAll('.workspace-nav [data-view]')];
const sidebar = $('#workspace-sidebar');
const toggle = $('#sidebar-toggle');
const mobile = matchMedia('(max-width: 760px)');
const labels = { monitor: '모니터링', data: '운전 데이터' };
let current = 'monitor';

function closeMenu(restoreFocus = false) {
  shell.classList.remove('sidebar-open');
  toggle.setAttribute('aria-expanded', 'false');
  toggle.setAttribute('aria-label', '메뉴 열기');
  if (restoreFocus) toggle.focus();
}

function showView(view, focus = false) {
  if (!labels[view]) return;
  current = view;
  document.body.dataset.view = view;
  details.hidden = false;
  details.open = view === 'data';
  $('#page-label').textContent = labels[view];
  $('#view-title').textContent = labels[view];
  for (const link of links) {
    if (link.dataset.view === view) link.setAttribute('aria-current', 'page');
    else link.removeAttribute('aria-current');
  }
  closeMenu();
  if (view === 'data') window.monitorCharts?.resize();
  if (focus) {
    $('#view-title').focus({ preventScroll: true });
    window.scrollTo({ top: 0, behavior: 'instant' });
  }
}

for (const link of links) link.addEventListener('click', event => {
  event.preventDefault();
  showView(link.dataset.view, true);
});
$('.wordmark').addEventListener('click', event => {
  event.preventDefault();
  showView('monitor', true);
});
details.addEventListener('toggle', () => {
  if (current === 'monitor' && details.open) showView('data');
  else if (current === 'data' && !details.open) showView('monitor');
});
toggle.addEventListener('click', () => {
  if (shell.classList.contains('sidebar-open')) return closeMenu();
  shell.classList.add('sidebar-open');
  toggle.setAttribute('aria-expanded', 'true');
  toggle.setAttribute('aria-label', '메뉴 닫기');
  (sidebar.querySelector('[aria-current="page"]') || links[0]).focus();
});
$('.sidebar-scrim').addEventListener('click', () => closeMenu(true));
mobile.addEventListener('change', () => closeMenu());
document.addEventListener('keydown', event => {
  if (!shell.classList.contains('sidebar-open')) return;
  if (event.key === 'Escape') closeMenu(true);
  if (event.key === 'Tab' && mobile.matches) {
    const items = [...sidebar.querySelectorAll('a[href]')];
    const first = items[0], last = items.at(-1);
    if (event.shiftKey && document.activeElement === first) { event.preventDefault(); last.focus(); }
    else if (!event.shiftKey && document.activeElement === last) { event.preventDefault(); first.focus(); }
  }
});
const expand = $('#camera-expand');
if (!document.fullscreenEnabled) expand.hidden = true;
expand.addEventListener('click', async () => {
  try {
    if (document.fullscreenElement) await document.exitFullscreen();
    else await $('#cameras').requestFullscreen();
  } catch { expand.title = '이 브라우저에서는 전체 화면을 사용할 수 없습니다.'; }
});
$('#camera-collapse').addEventListener('click', () => document.exitFullscreen().catch(() => {}));
document.addEventListener('fullscreenchange', () => {
  expand.querySelector('span').textContent = document.fullscreenElement ? '확대 종료' : '영상 확대';
});
showView(location.hash === '#monitor-details' ? 'data' : 'monitor');
if (location.hash === '#monitor-details') {
  const startAtTop = () => requestAnimationFrame(() => window.scrollTo({ top: 0, behavior: 'instant' }));
  if (document.readyState === 'complete') startAtTop();
  else window.addEventListener('load', startAtTop, { once: true });
}
window.addEventListener('pagehide', event => {
  if (!event.persisted) window.monitorCharts?.destroy();
});
