// Shared navigation for all racelab pages: <nav class="nav" data-nav="<current>"></nav>
const PAGES = [
  ["live", "/", "Live"],
  ["dashboard", "/dashboard", "Dashboard"],
  ["studio", "/studio", "Tracks"],
  ["annotate", "/annotate", "Label"],
];
for (const nav of document.querySelectorAll("nav.nav")) {
  const cur = nav.dataset.nav;
  nav.innerHTML = PAGES.map(([k, href, label]) =>
    `<a href="${href}" class="pill${k === cur ? " current" : ""}"${k === cur ? ' aria-current="page"' : ""}>${label}</a>`).join("");
}
