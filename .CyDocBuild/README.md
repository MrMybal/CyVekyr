# Build the CyVekyr manual

The generated reader lives in `../Documentation/`. Edit `manual/en/` and `manual/fr/`, then regenerate; never edit generated bundles or manifests. Both languages use the same page IDs, explicit anchors and current revision. Keep maintenance notes outside the manual roots.

Requirements: Node.js 22+ and a built **CyDoc 0.2.0** checkout or extracted package with its build dependencies installed. CyDoc is not obtained from an unrelated npm registry package. In the official CyDoc checkout, run `npm ci` and `npm run build` first.

From the CyVekyr repository root:

```sh
node .CyDocBuild/build.mjs --cydoc /path/to/CyDoc
node .CyDocBuild/build.mjs --check --cydoc /path/to/CyDoc
```

Replace `/path/to/CyDoc` with that checkout/package directory. Alternatively set `CYDOC_ROOT` and use `npm --prefix .CyDocBuild run build` or `npm --prefix .CyDocBuild run check`. The wrapper rejects every version other than 0.2.0 and copies the reader/tooling license notices. Both operations write the public export.

Open `Documentation/Documentation.html` directly in a browser and exercise both languages, the page tree, search, internal anchors and compact layout. Keep any screenshots or working reports in ignored `internal/`, outside the human manual. No optional media module is needed for this text and code manual.

The CMake installation includes the complete generated reader under `share/CyVekyr/Documentation/`. Node.js and the authoring workspace are not required by readers or C++ consumers.
