---
id: license
title: License and components
description: MIT terms and the separate scope of documentation dependencies.
section: Manual
parent: overview
order: 9
revision: 2
---

## CyVekyr {#cyvekyr}

CyVekyr is MIT licensed. Copyright © 2026 MrMybal CyberAlien. Preserve the license text accompanying sources and installed packages. The core uses the standard library, system threads and the Cyngine base, CySokl and CySkalyr, both MIT and installed separately; the optional Cyprisme bridge uses its separately installed MIT runtime.

Optional tracing uses MIT-licensed CyInsightLib 0.1.1. Its notice is installed under `share/CyVekyr/licenses/`. Also preserve the notice of the shared runtime distributed with your application.

## Documentation {#documentation}

This manual uses CyDoc **0.2.0**, under MIT, independently of the CyVekyr **0.2.2** library version. Generation uses marked for Markdown, Prism for highlighting and esbuild for bundling. Their full notices are distributed in `DocData/notices/`.

These tools are not C++ runtime dependencies. No optional media module or Three.js is included.

## Distribution {#distribution}

Distribute the complete `Documentation/` directory, including scripts, styles and notices. CMake installs it below `share/CyVekyr/`. Preserve the notices of CySkalyr, CySokl and any optional package you distribute.

Use the [repository](https://github.com/MrMybal/CyVekyr) for sources and the [issue tracker](https://github.com/MrMybal/CyVekyr/issues) for reports.
