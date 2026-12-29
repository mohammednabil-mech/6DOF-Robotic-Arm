export type Child = Node | string | number | null | undefined | false;

const DEFERRED = new Set(['value', 'checked', 'selected', 'disabled']);

/** Tiny hyperscript helper: h('div', {class:'x', onclick: fn}, child, ...) */
export function h<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  props: Record<string, unknown> = {},
  ...children: Child[]
): HTMLElementTagNameMap[K] {
  const el = document.createElement(tag);
  const deferred: Array<[string, unknown]> = [];
  for (const [k, v] of Object.entries(props)) {
    if (v === undefined || v === null || v === false) continue;
    if (k === 'class') el.className = String(v);
    else if (k.startsWith('on') && typeof v === 'function') el.addEventListener(k.slice(2).toLowerCase(), v as EventListener);
    else if (DEFERRED.has(k)) deferred.push([k, v]);
    else el.setAttribute(k, v === true ? '' : String(v));
  }
  for (const c of children) {
    if (c === null || c === undefined || c === false) continue;
    el.append(typeof c === 'number' ? String(c) : c);
  }
  for (const [k, v] of deferred) (el as unknown as Record<string, unknown>)[k] = v;
  return el;
}

/** Help bubble with a CSS tooltip. */
export const tip = (text: string): HTMLElement => h('span', { class: 'tip', 'data-tip': text, tabindex: 0 }, '?');

export function fmt(v: number, digits = 3): string {
  const s = v.toFixed(digits);
  return /^-0\.?0*$/.test(s) ? s.slice(1) : s;
}

export function section(title: string, ...body: Child[]): HTMLElement {
  return h('section', { class: 'card' }, h('h3', {}, title), ...body);
}

/** Coalesce many change events into one UI refresh per animation frame. */
export function rafThrottle(fn: () => void): () => void {
  let queued = false;
  return () => {
    if (queued) return;
    queued = true;
    requestAnimationFrame(() => { queued = false; fn(); });
  };
}

let collapsibleCount = 0;

/**
 * Wrap a component card in a collapsible panel. The panel header replaces the card's own leading
 * <h3> (same subject), keeping that heading's help bubbles; the toggle is a real button with
 * aria-expanded, and `startCollapsed` is honoured on first render.
 */
export function collapsiblePanel(title: string, content: HTMLElement, startCollapsed = false): HTMLElement {
  const bodyId = `collapsible-body-${++collapsibleCount}`;
  const indicator = h('span', { class: 'toggle-indicator', 'aria-hidden': 'true' });
  const toggle = h('button', { type: 'button', class: 'collapsible-toggle', 'aria-controls': bodyId }, title);
  const header = h('div', { class: 'collapsible-header' }, toggle);
  const heading = content.firstElementChild;
  if (heading instanceof HTMLHeadingElement && heading.tagName === 'H3') {
    header.append(...heading.querySelectorAll('.tip'));
    heading.remove();
  }
  header.append(indicator);
  const body = h('div', { class: 'collapsible-body', id: bodyId }, content);
  const wrapper = h('section', { class: 'collapsible-panel' }, header, body);
  const apply = (collapsed: boolean) => {
    body.hidden = collapsed;
    wrapper.classList.toggle('collapsed', collapsed);
    toggle.setAttribute('aria-expanded', String(!collapsed));
    indicator.textContent = collapsed ? '▸' : '▾';
  };
  apply(startCollapsed);
  toggle.addEventListener('click', () => apply(!body.hidden));
  // The rest of the header (not its help bubbles) is a larger click target for the same toggle.
  header.addEventListener('click', (event) => {
    if (event.target === header || event.target === indicator) toggle.click();
  });
  return wrapper;
}

export function numberField(opts: { value: number; min?: number; max?: number; step?: number | string; cls?: string; title?: string }): HTMLInputElement {
  return h('input', {
    type: 'number', class: opts.cls ?? 'num', value: opts.value, min: opts.min, max: opts.max,
    step: opts.step ?? 'any', title: opts.title, inputmode: 'decimal',
  });
}
