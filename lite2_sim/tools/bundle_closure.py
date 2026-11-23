"""Compute the import closure of the portable ``navigation_core`` package.

The bundle builders used to carry hand-maintained module lists.  Those lists
drifted from the source and produced exports that could not run their own
consumers (``ModuleNotFoundError: No module named navigation_core.depth``, and
later the reverse: dropping ``control``/``session``/``course``/``evaluation``
that shipped tools and tests import).  This module derives the file list from
the source itself with :mod:`ast` only, so it has no third-party dependencies
and can be imported from a standalone script.

The walk is seeded from ``navigation_core/__init__.py`` plus any shipped entry
files passed in ``seeds``.  Every import inside the included files is followed,
including imports inside function bodies: the archive ships replay tools and
tests whose lazy branches import ``navigation_core.session`` ->
``exploration_adapters`` and similar, and a bundle that drops those modules
fails only when the branch runs.  Optional heavy modules (torch, ultralytics)
are not pulled in unless a shipped entry actually references them.
"""

import ast
from pathlib import Path, PurePosixPath

__all__ = ["navigation_core_closure"]

_PACKAGE = "navigation_core"


def _imports(tree, include_lazy):
    """Return Import/ImportFrom nodes, optionally including function bodies."""

    imports = []

    class Visitor(ast.NodeVisitor):
        def __init__(self):
            self.depth = 0

        def visit_FunctionDef(self, node):
            self.depth += 1
            self.generic_visit(node)
            self.depth -= 1

        visit_AsyncFunctionDef = visit_FunctionDef

        def visit_Lambda(self, node):
            self.depth += 1
            self.generic_visit(node)
            self.depth -= 1

        def visit_Import(self, node):
            if include_lazy or self.depth == 0:
                imports.append(node)
            self.generic_visit(node)

        def visit_ImportFrom(self, node):
            if include_lazy or self.depth == 0:
                imports.append(node)
            self.generic_visit(node)

    Visitor().visit(tree)
    return imports


def _package_parts(relative):
    """Return the package parts (after ``navigation_core``) for a module file."""

    parts = list(PurePosixPath(relative).parts)
    return [_strip_py(part) for part in parts[:-1]]


def _strip_py(name):
    return name[:-3] if name.endswith(".py") else name


def _resolve_relative(package, level, module):
    """Resolve an ``ImportFrom`` with ``level > 0`` to absolute package parts."""

    drop = level - 1
    if drop > len(package):
        return None
    base = package[: len(package) - drop]
    if module:
        base = base + module.split(".")
    return base


def _target_parts(node, package):
    """Yield absolute module part lists (after ``navigation_core``) for a node."""

    if isinstance(node, ast.Import):
        for alias in node.names:
            if alias.name == _PACKAGE or alias.name.startswith(_PACKAGE + "."):
                yield alias.name.split(".")[1:]
        return

    module = node.module or ""
    if node.level:
        base = _resolve_relative(package, node.level, module)
        if base is None:
            return
    elif module == _PACKAGE or module.startswith(_PACKAGE + "."):
        base = module.split(".")[1:]
    else:
        # External package: not part of the navigation_core closure.
        return

    yield base
    for alias in node.names:
        if alias.name != "*":
            yield base + [alias.name]


def _resolve_chain(core_dir, parts):
    """Return existing files for an import of ``navigation_core.<parts>``.

    A module import executes the ``__init__.py`` of every enclosing package, so
    those are included even when only the leaf module is referenced.
    """

    found = []

    def add(relative):
        text = relative.as_posix()
        if text not in found and (core_dir / relative).is_file():
            found.append(text)

    if not parts:
        add(PurePosixPath("__init__.py"))
        return found

    for index in range(1, len(parts) + 1):
        add(PurePosixPath(*parts[:index]) / "__init__.py")

    add(PurePosixPath(*parts[:-1]) / (parts[-1] + ".py"))
    return found


def navigation_core_closure(core_dir, include_lazy=False, seeds=()):
    """Return sorted POSIX paths, relative to ``core_dir``, in the closure.

    ``core_dir`` points at the ``navigation_core`` package directory.  The walk
    starts from ``__init__.py`` and follows imports of the ``navigation_core``
    package.  ``seeds`` are extra entry files (tools, tests, hardware scripts)
    that ship in the same archive; their absolute ``navigation_core.*`` imports
    are added to the roots.  ``include_lazy=True`` also follows imports inside
    function bodies, which is required for archives that ship lazy consumers.
    """

    root = Path(core_dir)
    if not (root / "__init__.py").is_file():
        raise FileNotFoundError(
            "navigation_core package not found at {}".format(root)
        )

    seen = set()
    pending = ["__init__.py"]
    for seed in seeds:
        seed_path = Path(seed)
        if not seed_path.is_file():
            raise FileNotFoundError("closure seed not found: {}".format(seed_path))
        tree = ast.parse(seed_path.read_bytes(), filename=str(seed_path))
        for node in _imports(tree, include_lazy=True):
            for parts in _target_parts(node, []):
                for candidate in _resolve_chain(root, parts):
                    if candidate not in seen:
                        pending.append(candidate)

    while pending:
        relative = pending.pop()
        if relative in seen:
            continue
        seen.add(relative)

        source = root / relative
        tree = ast.parse(source.read_bytes(), filename=str(source))
        package = _package_parts(relative)
        for node in _imports(tree, include_lazy):
            for parts in _target_parts(node, package):
                for candidate in _resolve_chain(root, parts):
                    if candidate not in seen:
                        pending.append(candidate)

    return sorted(seen)