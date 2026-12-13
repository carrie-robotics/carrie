# Carrie documentation site

Docusaurus reads the Markdown under [docs/](../docs) directly: the
[design pages](../docs/design/README.md) and the build pages in
[docs/build/](../docs/build/assembly.md). The
explicit sidebar order is in [sidebars.js](sidebars.js). Add new pages there
and link them by Markdown filename so the same links work on GitHub.

## Local preview

Use Node 22 and npm. From the repository root, Pixi can open a shell with
only the docs dependencies.

```sh
pixi shell -e docs
```

In that shell or with Node 22 already on the path, run the following from
the repository root. Git LFS supplies the existing drive illustrations.

```sh
git lfs pull --include="docs/images/**"
cd website
npm ci
npm start
```

Open [the local site](http://localhost:3000/carrie/). For a production check,
run these commands from `website/`.

```sh
npm run build
npm run serve
```

The build writes `website/build/` for the `/carrie/` project path. Pull
requests run the build only. Publishing to GitHub Pages is a separate step.
