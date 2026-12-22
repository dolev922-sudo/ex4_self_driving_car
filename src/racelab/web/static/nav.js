// Shared navigation for all racelab pages: <nav class="nav" data-nav="<current>"></nav>
const PAGES = [
  ["live", "/", "Live"],
  ["dashboard", "/dashboard", "Dashboard"],
  ["studio", "/studio", "Tracks"],
];
// The Label page (/annotate, M6 perception AI) is frozen (D-047): still served, not in the menu.
for (const nav of document.querySelectorAll("nav.nav")) {
  const cur = nav.dataset.nav;
  nav.innerHTML = PAGES.map(([k, href, label]) =>
    `<a href="${href}" class="pill${k === cur ? " current" : ""}"${k === cur ? ' aria-current="page"' : ""}>${label}</a>`).join("");
}
