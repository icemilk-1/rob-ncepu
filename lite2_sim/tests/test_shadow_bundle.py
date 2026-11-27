"""Onboard shadow bundle completeness: no hand-maintained module list may drop files."""

import ast
import importlib.util
from pathlib import Path
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BUILDER = ROOT / "lite2_sim" / "tools" / "packaging" / "build_onboard_shadow_bundle.py"
STAGE_NAME = "lite2_onboard_shadow_m25"


def _load_builder():
    spec = importlib.util.spec_from_file_location("shadow_builder_under_test", BUILDER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _staged_files(stage):
    return {
        path.relative_to(stage).as_posix()
        for path in stage.rglob("*")
        if path.is_file()
    }


def test_shadow_bundle_includes_every_onboard_module_and_package_marker():
    scratch = ROOT / "tmp"
    scratch.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=scratch) as temporary:
        output = Path(temporary) / "bundle"
        _load_builder().build(output)
        files = _staged_files(output / STAGE_NAME)

        # Every onboarding module is collected by directory; a newly added file
        # must not require editing a tuple again.
        for path in sorted((ROOT / "lite2_sim" / "onboard").glob("*.py")):
            relative = path.relative_to(ROOT).as_posix()
            assert relative in files, f"机载包缺少 {relative}"

        # The planner suggestion client is imported by runtime.py; a missing
        # file only fails when nav.motion_source=teb is enabled.
        assert "lite2_sim/onboard/planner_suggestion.py" in files

        # The ingress imports pose_gate behind a try/except; omitting it would
        # silently disable the correction gate instead of failing loudly.
        assert "lite2_sim/hardware/pose_gate.py" in files

        # Package markers keep the bundle's import identity equal to the source
        # tree (regular package instead of a namespace portion).
        assert "lite2_sim/__init__.py" in files
        assert "lite2_sim/hardware/__init__.py" in files

        # host_ui/app is collected by directory, so every module must be present
        # (not only the two files a hand-written test might remember).
        for path in sorted((ROOT / "host_ui" / "app").rglob("*.py")):
            if "__pycache__" in path.parts:
                continue
            relative = path.relative_to(ROOT).as_posix()
            assert relative in files, f"host_ui/app 缺少 {relative}"


def _resolve_target(target):
    """Map an absolute module name to its source path, or None for a symbol."""
    parts = target.split(".")
    if parts[0] == "navigation_core":
        prefix = "lite2_sim/controllers/sensor_capture/navigation_core"
        parts = parts[1:]
    else:
        prefix = ""
    base = "/".join(([prefix] if prefix else []) + parts)
    for candidate in (base + ".py", base + "/__init__.py"):
        if (ROOT / candidate).is_file():
            return candidate
    return None


def _stage_relative(rel):
    return "/".join(rel.split("/")[:-1])


def _import_targets(rel):
    """Yield (line, absolute target, required) for one staged file.

    ``required`` marks module imports (Import names, ImportFrom.module, relative
    base). Alias expansions are optional: a name without a source file is a
    symbol, while a required target without a source file is a typo and fails.
    """
    tree = ast.parse((ROOT / rel).read_text(encoding="utf-8"))
    package = _stage_relative(rel).split("/") if _stage_relative(rel) else []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                yield node.lineno, alias.name, True
        elif isinstance(node, ast.ImportFrom):
            if node.level:
                climb = node.level - 1
                base = package[:len(package) - climb] if climb <= len(package) else []
                if node.module:
                    base = base + node.module.split(".")
                if base:
                    yield node.lineno, ".".join(base), True
                for alias in node.names:
                    if alias.name == "*":
                        continue
                    candidate = ".".join(base + alias.name.split("."))
                    if _resolve_target(candidate):
                        yield node.lineno, candidate, False
            else:
                module = node.module or ""
                if module:
                    yield node.lineno, module, True
                for alias in node.names:
                    if alias.name == "*":
                        continue
                    candidate = (module + "." + alias.name) if module else alias.name
                    if _resolve_target(candidate):
                        yield node.lineno, candidate, False


def _dynamic_core_targets(rel):
    tree = ast.parse((ROOT / rel).read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call) or not node.args:
            continue
        func = node.func
        name = func.id if isinstance(func, ast.Name) else (
            func.attr if isinstance(func, ast.Attribute) else ""
        )
        if name not in ("import_module", "__import__"):
            continue
        arg = node.args[0]
        if (isinstance(arg, ast.Constant) and isinstance(arg.value, str)
                and arg.value.startswith(("lite2_sim", "host_ui", "navigation_core"))):
            yield node.lineno, arg.value


def test_staged_python_imports_resolve():
    """Every staged .py (onboard, host_ui/app, hardware) resolves inside the zip."""
    scratch = ROOT / "tmp"
    scratch.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=scratch) as temporary:
        output = Path(temporary) / "bundle"
        _load_builder().build(output)
        files = _staged_files(output / STAGE_NAME)
        missing = []
        for rel in sorted(name for name in files if name.endswith(".py")):
            if not (ROOT / rel).is_file():
                continue
            for line, target, required in _import_targets(rel):
                if not target.startswith(("lite2_sim", "host_ui", "navigation_core")):
                    continue
                resolved = _resolve_target(target)
                if resolved is None:
                    if required:
                        missing.append(f"{rel}:{line} -> {target} (源码中不存在该模块)")
                elif resolved not in files:
                    missing.append(f"{rel}:{line} -> {target} ({resolved})")
        assert not missing, (
            "shadow 包内的 Python 导入无法在包内解析（目录收集与手写清单不一致）：\n"
            + "\n".join(f"  - {item}" for item in missing)
        )


def test_shadow_bundle_has_no_implicit_dynamic_imports():
    """Dynamic package imports cannot be proven by static closure; reject them."""
    scratch = ROOT / "tmp"
    scratch.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=scratch) as temporary:
        output = Path(temporary) / "bundle"
        _load_builder().build(output)
        files = _staged_files(output / STAGE_NAME)
        offenders = []
        for rel in sorted(name for name in files if name.endswith(".py")):
            if not (ROOT / rel).is_file():
                continue
            for line, target in _dynamic_core_targets(rel):
                offenders.append(f"{rel}:{line} -> {target}")
        assert not offenders, (
            "shadow 包内文件用动态导入引用项目模块，静态完整性无法证明；"
            "请改为显式 import：\n" + "\n".join(f"  - {item}" for item in offenders)
        )