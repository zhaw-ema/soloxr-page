// Charts drawn from the data tables in the page. Each table stays in the page, hidden from view,
// as the text version of its chart for screen readers.
//   data-chart="bars":  grouped horizontal bars, one group per table row, one bar per series column.
//   data-chart="stack": one stacked bar per row, its parts in column order, the total at its end.
// The table's data-unit, data-max and data-step set the axis; each cell's data-v holds the value.
// Bars grow in when the chart scrolls into view; hovering a mark shows its value and series.
(() => {
  const reduceMotion = matchMedia('(prefers-reduced-motion: reduce)').matches;
  const SWEEP_S = 2.4; // stack chart: time for the growing bars to cross the whole axis
  const el = (tag, cls, text) => {
    const n = document.createElement(tag);
    if (cls) n.className = cls;
    if (text !== undefined) n.textContent = text;
    return n;
  };
  const pct = (x) => `${Math.max(0, Math.min(1, x)) * 100}%`;
  const fmt = (v, unit) => `${v} ${unit}`;

  const tip = el('div', 'chart-tip');
  tip.hidden = true;
  tip.setAttribute('role', 'tooltip');
  document.body.append(tip);
  function showTip(mark, value, label) {
    tip.replaceChildren(el('b', '', value), el('span', '', label));
    tip.hidden = false;
    const r = mark.getBoundingClientRect();
    const w = tip.offsetWidth;
    const x = Math.min(Math.max(r.left + r.width / 2 - w / 2, 8), innerWidth - w - 8);
    tip.style.transform = `translate(${x + scrollX}px, ${r.top + scrollY - tip.offsetHeight - 8}px)`;
  }
  const hideTip = () => (tip.hidden = true);

  // Every value is also printed on the chart and kept in the table, so the tooltip only adds the
  // series name; the drawn chart stays out of the keyboard order and the accessibility tree.
  function interactive(mark, value, label) {
    mark.addEventListener('pointerenter', () => showTip(mark, value, label));
    mark.addEventListener('pointerleave', hideTip);
  }

  function axis(max, step, unit) {
    const ticks = el('div', 'chart-axis');
    ticks.setAttribute('aria-hidden', 'true');
    for (let v = 0; v <= max + 1e-9; v += step) {
      const t = el('span', '', v === max ? fmt(v, unit) : String(v));
      t.style.left = pct(v / max);
      ticks.append(t);
    }
    return ticks;
  }

  // Vertical hairlines at the ticks, behind the bars of one row.
  function gridLines(max, step) {
    const g = el('div', 'chart-lines');
    g.setAttribute('aria-hidden', 'true');
    for (let v = 0; v <= max + 1e-9; v += step) {
      const l = el('i');
      l.style.left = pct(v / max);
      g.append(l);
    }
    return g;
  }

  function legend(items) {
    const l = el('p', 'chart-legend');
    for (const [cls, name] of items) {
      const s = el('span');
      s.append(el('i', `key ${cls}`), document.createTextNode(name));
      l.append(s);
    }
    return l;
  }

  function bars(fig, table) {
    const unit = table.dataset.unit;
    const max = Number(table.dataset.max);
    const step = Number(table.dataset.step);
    const series = [...table.tHead.rows[0].cells].slice(1).map((c) => ({ key: c.dataset.series, name: c.textContent }));
    const rows = [...table.tBodies[0].rows];
    const plot = el('div', 'chart-plot');
    plot.setAttribute('aria-hidden', 'true');
    plot.append(legend(series.map((s) => [s.key, s.name])));
    const grid = el('div', 'chart-grid');
    const focusRoot = fig.dataset.focusTarget ? document.querySelector(fig.dataset.focusTarget) : null;
    for (const row of rows) {
      const name = row.cells[0].textContent;
      const label = el('div', 'chart-label', name);
      const cell = el('div', 'chart-cell');
      cell.append(gridLines(max, step));
      series.forEach((s, i) => {
        const v = Number(row.cells[i + 1].dataset.v);
        const bar = el('div', `bar ${s.key}`);
        bar.style.width = pct(v / max);
        const value = el('span', 'bar-value', fmt(v, unit));
        value.style.left = pct(v / max);
        const lane = el('div', 'lane');
        lane.append(bar, value);
        cell.append(lane);
        interactive(bar, fmt(v, unit), `${s.name}, ${name.toLowerCase()}`);
      });
      if (focusRoot && row.dataset.phase) {
        for (const n of [label, cell]) {
          n.addEventListener('pointerenter', () => (focusRoot.dataset.focus = row.dataset.phase));
          n.addEventListener('pointerleave', () => delete focusRoot.dataset.focus);
        }
      }
      grid.append(label, cell);
    }
    grid.append(el('div'), axis(max, step, unit));
    plot.append(grid);
    fig.append(plot);
    // The timeline legend highlights its phase too.
    if (focusRoot) {
      for (const item of focusRoot.querySelectorAll('.legend [data-phase]')) {
        item.addEventListener('pointerenter', () => (focusRoot.dataset.focus = item.dataset.phase));
        item.addEventListener('pointerleave', () => delete focusRoot.dataset.focus);
      }
    }
  }

  function stack(fig, table) {
    const unit = table.dataset.unit;
    const max = Number(table.dataset.max);
    const step = Number(table.dataset.step);
    const head = [...table.tHead.rows[0].cells];
    const parts = head.filter((c) => c.dataset.part).map((c) => ({ key: c.dataset.part, name: c.textContent, col: head.indexOf(c) }));
    const totalCol = head.findIndex((c) => c.hasAttribute('data-total'));
    const plot = el('div', 'chart-plot');
    plot.setAttribute('aria-hidden', 'true');
    plot.append(legend(parts.map((p) => [p.key, p.name])));
    const grid = el('div', 'chart-grid');
    const inside = [];
    for (const row of table.tBodies[0].rows) {
      const th = row.cells[0];
      const name = th.firstChild.textContent.trim();
      const sub = th.querySelector('span')?.textContent ?? '';
      const label = el('div', 'chart-label');
      label.append(el('b', '', name), el('span', '', sub));
      const cell = el('div', 'chart-cell');
      cell.append(gridLines(max, step));
      const lane = el('div', 'lane');
      let at = 0;
      for (const p of parts) {
        const td = row.cells[p.col];
        const v = Number(td.dataset.v);
        const seg = el('div', `part ${p.key}`);
        seg.style.left = pct(at / max);
        seg.style.width = pct(v / max);
        seg.style.setProperty('--delay', `${(at / max) * SWEEP_S}s`);
        seg.style.setProperty('--dur', `${(v / max) * SWEEP_S}s`);
        const text = el('span', '', td.textContent);
        seg.append(text);
        inside.push([seg, text]);
        lane.append(seg);
        interactive(seg, td.textContent, `${name}: ${p.name.toLowerCase()}`);
        at += v;
      }
      const total = row.cells[totalCol];
      const end = el('span', 'bar-value total', total.textContent);
      end.style.left = pct(Number(total.dataset.v) / max);
      end.style.setProperty('--delay', `${(at / max) * SWEEP_S}s`);
      lane.append(end);
      cell.append(lane);
      grid.append(label, cell);
    }
    grid.append(el('div'), axis(max, step, unit));
    plot.append(grid);
    fig.append(plot);
    // A part's own label shows only where it fits; the tooltip and the table carry it otherwise.
    const fit = () => {
      for (const [seg, text] of inside) {
        text.hidden = false;
        text.hidden = text.scrollWidth + 14 > seg.clientWidth;
      }
    };
    new ResizeObserver(fit).observe(grid);
  }

  const KINDS = { bars, stack };
  const reveal = new IntersectionObserver(
    (entries) => {
      for (const e of entries) {
        if (!e.isIntersecting) continue;
        e.target.classList.add('shown');
        reveal.unobserve(e.target);
      }
    },
    { threshold: 0.45 },
  );
  for (const fig of document.querySelectorAll('[data-chart]')) {
    const table = fig.querySelector('table.chart-data');
    if (!table || !KINDS[fig.dataset.chart]) continue;
    KINDS[fig.dataset.chart](fig, table);
    if (reduceMotion) fig.classList.add('shown');
    else reveal.observe(fig);
  }
  addEventListener('scroll', hideTip, { passive: true });
})();
