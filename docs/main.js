// SoloXR project page: theme toggle, BibTeX copy, and videos that play while on screen. The
// simulator snippets are in sim/stage.js.
const root = document.documentElement;

// Theme: the inline script in <head> sets the first value, this button flips it.
document.querySelector('.theme')?.addEventListener('click', () => {
  const next = root.dataset.theme === 'dark' ? 'light' : 'dark';
  root.dataset.theme = next;
  localStorage.setItem('theme', next);
});

// BibTeX copy
document.querySelector('.copy')?.addEventListener('click', async (e) => {
  const button = e.currentTarget;
  await navigator.clipboard.writeText(document.querySelector('.bib pre').textContent.trim());
  button.textContent = 'Copied';
  setTimeout(() => { button.textContent = 'Copy'; }, 1500);
});

// Videos play while on screen and stop when scrolled away; with reduced motion they wait for the
// reader, who gets the player controls instead.
const still = matchMedia('(prefers-reduced-motion: reduce)').matches;
const videos = document.querySelectorAll('video[data-autoplay]');
const onScreen = new IntersectionObserver(
  (entries) => {
    for (const { target, isIntersecting } of entries) {
      if (isIntersecting) target.play().catch(() => {});
      else target.pause();
    }
  },
  { threshold: 0.35 },
);
for (const v of videos) {
  if (still) v.controls = true;
  else onScreen.observe(v);
}

// The stills of the videos further down (data-poster) load once a video is within one screen height
// of view, so they do not compete with the hero video and its still when the page loads.
const near = new IntersectionObserver(
  (entries) => {
    for (const { target, isIntersecting } of entries) {
      if (!isIntersecting) continue;
      target.poster = target.dataset.poster;
      near.unobserve(target);
    }
  },
  { rootMargin: '0px 0px 100% 0px' },
);
for (const v of document.querySelectorAll('video[data-poster]')) near.observe(v);
