# ns3sionna project website

Static, build-free landing page for the [ns3sionna](https://github.com/tkn-tub/ns3sionna)
project, published through GitHub Pages from the `gh-pages` branch.

## Layout

```
website/
├── index.html      the site (single page, all styles inline, no build step)
├── assets/         images used by the site (logo, dashboard, scenes)
├── publish.sh      syncs index.html + assets/ to the gh-pages branch
└── proposals/      archived design drafts (not published)
```

## Preview locally

```bash
cd website
python3 -m http.server 8000
# open http://localhost:8000
```

No build tooling is required; `index.html` is fully self-contained apart from
the images in `assets/`. Keep external links absolute (GitHub, arXiv) and image
links relative so the page also works from a local file or any subpath.

## Editing guidelines

- Content sources of truth: `README.md`, `doc/mimo-phy.md`, `doc/ris.md`,
  `doc/passive-objects.md`, `doc/dashboard.md`. Update the site when a feature,
  version pin (ns-3.40, Sionna RT 2.2, Mitsuba 3.9) or contact changes.
- New images go into `assets/` and are referenced relatively (`assets/foo.png`).
- The site is one page with anchor navigation (`#features`, `#architecture`,
  `#examples`, `#quickstart`, `#docs`, `#citation`). Add new anchors before
  adding subpages; subpages would need their own `index.html` plus nav updates.

## Publishing

```bash
bash website/publish.sh
# or against an explicit remote/URL (e.g. SSH when HTTPS has no credentials):
REMOTE=git@github.com:tkn-tub/ns3sionna.git bash website/publish.sh
```

The script copies `index.html` and `assets/` into the `gh-pages` branch tree
(replacing it) and pushes to `origin`. Enable once under
**Settings → Pages → Source: Deploy from a branch → `gh-pages` / `/ (root)`**;
after that every publish is live at the repository's Pages URL within a minute.