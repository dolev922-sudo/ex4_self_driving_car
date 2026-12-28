// Shared top bar parts: <a class="brand"></a> and <nav class="nav" data-nav="<current>"></nav>
const PAGES = [
  ["live", "/", "Live"],
  ["draw", "/draw", "Draw & Drive"],
  ["studio", "/studio", "Tracks"],
  ["dashboard", "/dashboard", "Dashboard"],
];
const LOGO = `<svg viewBox="0 0 24 24" fill="none" stroke="var(--accent)" stroke-width="2.4" stroke-linecap="round" aria-hidden="true">
  <path d="M4 20c0-6 3-7 7-8s6-3 6-6"/><circle cx="17" cy="4.5" r="2" fill="var(--accent)" stroke="none"/></svg>`;
for (const b of document.querySelectorAll("a.brand")) { b.href = "/"; b.innerHTML = `${LOGO}racelab`; }
// The Label page (/annotate, M6 perception AI) is frozen (D-047): still served, not in the menu.
for (const nav of document.querySelectorAll("nav.nav")) {
  const cur = nav.dataset.nav;
  nav.setAttribute("aria-label", "Pages");
  nav.innerHTML = PAGES.map(([k, href, label]) =>
    `<a href="${href}"${k === cur ? ' class="current" aria-current="page"' : ""}>${label.replace("&", "&amp;")}</a>`).join("");
}
