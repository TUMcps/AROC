// Progressive enhancement: content is readable without JavaScript.
document.body.classList.add('loaded');

const featureRows = document.querySelectorAll('#features .feature-row');
if (featureRows.length && 'IntersectionObserver' in window &&
    window.matchMedia('(min-width: 992px) and (prefers-reduced-motion: no-preference)').matches) {
  const reveal = (row, animate = false) => {
    if (!row.hasAttribute('data-feature-pending')) return;
    if (animate) row.setAttribute('data-feature-revealed', '');
    row.removeAttribute('data-feature-pending');
    observer.unobserve(row);
    row.removeEventListener('focusin', revealOnFocus);
  };
  const revealOnFocus = event => reveal(event.currentTarget);
  const observer = new IntersectionObserver(entries => {
    for (const {target, isIntersecting, boundingClientRect} of entries) {
      if (!isIntersecting) continue;
      // When a scroll jump puts the row high in the viewport, show it immediately.
      const animate = boundingClientRect.top > window.innerHeight / 2 && !target.matches(':target,:focus-within');
      reveal(target, animate);
    }
  }, {rootMargin:'0px 0px -96px'});

  for (const row of featureRows) {
    const {top, bottom} = row.getBoundingClientRect();
    if ((top < window.innerHeight && bottom > 0) || row.matches(':target')) continue;
    row.setAttribute('data-feature-pending', '');
    row.addEventListener('focusin', revealOnFocus);
    observer.observe(row);
  }
}

document.getElementById('navbarToggler')?.addEventListener('click', event => {
  const link = event.target.closest('a');
  const menu = event.currentTarget;
  if (link && !link.matches('[data-bs-toggle]') && menu.classList.contains('show')) {
    window.bootstrap?.Collapse.getOrCreateInstance(menu, {toggle:false}).hide();
  }
});

function copyWithSelection(text) {
  const focused = document.activeElement;
  const selection = document.getSelection();
  const ranges = [];
  for (let i = 0; i < (selection?.rangeCount ?? 0); i++) {
    ranges.push(selection.getRangeAt(i).cloneRange());
  }

  const field = document.createElement('textarea');
  field.value = text;
  field.readOnly = true;
  field.tabIndex = -1;
  field.style.cssText = 'position:fixed;top:0;left:0;width:1px;height:1px;opacity:0;pointer-events:none';
  document.body.append(field);

  try {
    field.focus({preventScroll: true});
    field.select();
    field.setSelectionRange(0, field.value.length);
    return document.execCommand('copy');
  } catch {
    return false;
  } finally {
    field.remove();
    focused?.focus?.({preventScroll: true});
    if (selection) {
      selection.removeAllRanges();
      for (const range of ranges) selection.addRange(range);
    }
  }
}

async function copyCode(text) {
  try {
    if (navigator.clipboard?.writeText) {
      await navigator.clipboard.writeText(text);
      return true;
    }
  } catch {
    // The browser may restrict clipboard access, even over HTTPS.
  }
  return copyWithSelection(text);
}

function enableCodeExpansion(example, pre) {
  const button = example.querySelector('button.expand-matlab-code');
  if (!pre || !button) return;
  const header = button.closest('.example-code-header');
  const toolbar = button.closest('.example-code-toolbar');
  const sectionName = pre.dataset.codeStart;
  const sectionStart = sectionName && window.matchMedia('(min-width: 992px)').matches
    ? Array.from(pre.querySelectorAll('.matlab-line')).find(line => line.textContent.trim() === sectionName)
    : null;
  let collapsedScrollTop;
  if (sectionStart) {
    const line = sectionStart.getBoundingClientRect();
    const leading = (parseFloat(getComputedStyle(pre).lineHeight) - line.height) / 2;
    const viewportTop = pre.getBoundingClientRect().top + pre.clientTop;
    pre.scrollTop += line.top - viewportTop - leading;
  }

  const updateVisibility = () => {
    button.hidden = !example.hasAttribute('data-code-expanded') && pre.scrollHeight <= pre.clientHeight + 1;
  };
  button.addEventListener('click', () => {
    const expanded = !example.hasAttribute('data-code-expanded');
    const wasPinned = !expanded && header && toolbar && getComputedStyle(header).position === 'sticky' &&
      toolbar.getBoundingClientRect().top > example.getBoundingClientRect().top + 1;
    if (expanded && sectionStart) collapsedScrollTop = pre.scrollTop;
    example.toggleAttribute('data-code-expanded', expanded);
    if (!expanded && sectionStart) pre.scrollTop = collapsedScrollTop;
    button.setAttribute('aria-expanded', String(expanded));
    button.textContent = expanded ? 'Collapse code' : 'Expand code';
    updateVisibility();
    if (wasPinned) header.scrollIntoView({block: 'start', inline: 'nearest'});
    button.focus({preventScroll: true});
  });
  updateVisibility();
  if (typeof ResizeObserver === 'function') {
    new ResizeObserver(updateVisibility).observe(pre);
  } else {
    window.addEventListener('resize', updateVisibility);
  }
}

document.querySelectorAll('.example-code').forEach(example => {
  enableCodeExpansion(example, example.querySelector('pre'));
  const code = example.querySelector('pre > code');
  const button = example.querySelector('button.copy-matlab-code');
  const status = example.querySelector('.copy-status');
  if (!code || !button || !status) return;

  const label = button.textContent;
  let copying = false;
  let resetLabel;
  button.hidden = false;
  button.addEventListener('click', async () => {
    if (copying) return;
    copying = true;
    clearTimeout(resetLabel);
    button.textContent = label;
    status.textContent = '';
    delete status.dataset.state;

    const copied = await copyCode(code.textContent);
    if (copied) {
      status.dataset.state = 'success';
      status.textContent = 'Code copied.';
      button.textContent = 'Copied';
      resetLabel = setTimeout(() => { button.textContent = label; }, 1600);
    } else {
      status.dataset.state = 'error';
      status.textContent = 'Could not copy. Select the code or download the MATLAB script.';
    }
    copying = false;
  });
});
