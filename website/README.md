# ns3sionna project website

Static landing page for the [ns3sionna](https://github.com/tkn-tub/ns3sionna)
project. It can be deployed from the `gh-pages` branch on GitHub Pages.

## Layout

```
website/
├── index.html      the site (single page, all styles inline, no build step)
├── assets/         images used by the site (logo, dashboard, scenes)
├── publish.sh      syncs index.html + assets/ to the gh-pages branch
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

- Check the site against the [main README](../README.md), [quick start](../doc/quick-start.md),
  [PHY reference](../doc/mimo-phy.md), [RIS guide](../doc/ris.md),
  [passive-object reference](../doc/passive-objects.md) and [dashboard docs](../doc/dashboard.md).
- New images go into `assets/` and are referenced relatively (`assets/foo.png`).
- After updating the architecture cards, capture the `.arch` element in a
  desktop browser and refresh the README image at `doc/img/architecture.png`.
- The site is one page with anchor navigation (`#features`, `#architecture`,
  `#examples`, `#quickstart`, `#docs`, `#citation`). Add new anchors before
  adding subpages; subpages would need their own `index.html` plus nav updates.

## Publishing

```bash
bash website/publish.sh
# or against an explicit remote/URL (e.g. SSH when HTTPS has no credentials):
REMOTE=git@github.com:tkn-tub/ns3sionna.git bash website/publish.sh
```

Merge the linked documentation and examples into `main` before publishing
so their URLs resolve on GitHub. The script replaces the target branch tree
with `index.html` and `assets/` and pushes to the selected remote. If the
content matches the remote branch, it exits without creating a commit.
Enable **Settings → Pages → Source: Deploy from a branch → `gh-pages` /
`/ (root)`** and check the Pages deployment after publishing.
