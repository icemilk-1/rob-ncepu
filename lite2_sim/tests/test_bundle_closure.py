"""Tests for the navigation_core import closure and its bundle consumers.

These tests reproduce two opposite defects the hand-maintained module lists
caused: eagerly imported modules were omitted (``ModuleNotFoundError:
navigation_core.depth``), and non-eager modules imported by shipped tools/tests
(control/session/course/evaluation) were omitted when the list was replaced by
an eager-only closure.  The closure must therefore be seeded from the shipped
entry files and must follow lazy imports too.
"""

import ast
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import zipfile

import pytest

ROOT = Path(__file__).resolve().parents[2]
PROJECT = ROOT / "lite2_sim"
TOOLS = PROJECT / "tools"
CORE = PROJECT / "controllers" / "sensor_capture" / "navigation_core"

#: Independent expectation: modules the archive's own consumers import.
REQUIRED_MODULES = (
    # eager __init__ chain
    "contracts.py",
    "depth.py",
    "multimodal.py",
    "pure_pursuit.py",
    "spatial_guard.py",
    "race_stages.py",
    "grid.py",
    "planner.py",
    "local_policy.py",
    # imported by shipped tools/tests/hardware
    "control.py",
    "session.py",
    "course.py",
    "terrain.py",
    "evaluation.py",
    # lazy branch of session / controller adapter
    "exploration_adapters.py",
    "controller_adapter.py",
    "execution_adapters/__init__.py",
    "execution_adapters/ros1_twist.py",
)

#: Not referenced by any shipped consumer; pulling it in would drag optional
#: heavy dependencies into the archive.
OPTIONAL_MODULES = ("soccer_vision.py", "rescue.py", "artifacts.py")


def _load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _temporary_directory():
    scratch = ROOT / "tmp"
    scratch.mkdir(parents=True, exist_ok=True)
    return tempfile.TemporaryDirectory(dir=scratch)


def _builder():
    return _load_module("bundle_deployment_builder_helper",
                        TOOLS / "packaging" / "build_lite2_deployment.py")


def _closure():
    module = _load_module("bundle_closure_under_test", TOOLS / "packaging" / "bundle_closure.py")
    builder = _builder()
    seeds = [PROJECT / name for name in builder.EXTRA_FILES
             if name.endswith(".py")
             and builder.references_navigation_core(PROJECT / name)]
    return module.navigation_core_closure(CORE, include_lazy=True, seeds=seeds)


def _module_file(parts):
    """Return the relative file for a module path, or None when it is a symbol."""
    base = CORE.joinpath(*parts)
    if base.with_suffix(".py").is_file():
        return "/".join(parts) + ".py"
    if (base / "__init__.py").is_file():
        return "/".join(parts) + "/__init__.py"
    return None


def _target_file(target):
    """Map a ``navigation_core.*`` module name to a relative source file."""
    parts = target.split(".")[1:]
    if not parts:
        return "__init__.py" if (CORE / "__init__.py").is_file() else None
    return _module_file(parts)


def _navigation_core_targets(path):
    """Yield definite ``navigation_core`` module targets in one source file.

    Relative imports are resolved against the file's package; entries outside
    the package only contribute absolute imports. Aliases are only yielded when
    a matching source file exists, otherwise the name is a symbol re-export.
    """
    try:
        relative = path.relative_to(CORE)
        in_core = True
        package = list(relative.with_suffix("").parts)[:-1]
    except ValueError:
        in_core = False
        package = []
    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name == "navigation_core" or alias.name.startswith("navigation_core."):
                    yield alias.name
        elif isinstance(node, ast.ImportFrom):
            if node.level:
                if not in_core:
                    continue
                climb = node.level - 1
                base = package[:len(package) - climb] if climb <= len(package) else []
                if node.module:
                    base = base + node.module.split(".")
                yield "navigation_core" if not base else "navigation_core." + ".".join(base)
                prefix = base
            else:
                module = node.module or ""
                if not (module == "navigation_core" or module.startswith("navigation_core.")):
                    continue
                yield module
                prefix = module.split(".")[1:]
            for alias in node.names:
                if alias.name == "*":
                    continue
                parts = prefix + alias.name.split(".")
                if _module_file(parts):
                    yield "navigation_core." + ".".join(parts)


def _expected_closure():
    """Independent BFS using this test's own AST scanner (not the production walk)."""
    builder = _builder()
    seen = set()
    queue = []

    def add(relative):
        if relative and relative not in seen:
            seen.add(relative)
            queue.append(relative)

    add("__init__.py")
    for name in builder.EXTRA_FILES:
        path = PROJECT / name
        if not name.endswith(".py") or not path.is_file():
            continue
        for target in _navigation_core_targets(path):
            add(_target_file(target))
    while queue:
        relative = queue.pop()
        for target in _navigation_core_targets(CORE / relative):
            add(_target_file(target))
    return seen


def _target_exists(target, closure):
    parts = target.split(".")[1:]
    if not parts:
        return "__init__.py" in closure
    return (
        "/".join(parts) + ".py" in closure
        or "/".join(parts) + "/__init__.py" in closure
    )


@pytest.fixture(scope="module")
def deployment_archive():
    builder = _load_module(
        "bundle_deployment_builder_fixture", TOOLS / "packaging" / "build_lite2_deployment.py"
    )
    with _temporary_directory() as scratch:
        archive = builder.build(Path(scratch) / "deployment")
        yield archive, Path(scratch)


def test_closure_covers_shipped_consumers():
    closure = _closure()
    for name in REQUIRED_MODULES:
        assert name in closure, f"闭包缺少 {name}"
    for name in OPTIONAL_MODULES:
        assert name not in closure, f"闭包不应包含未被引用的可选模块 {name}"


def test_closure_is_transitively_complete():
    """任何包含文件里的 navigation_core 导入（含惰性）都必须落在闭包内。"""
    closure = set(_closure())
    missing = []
    for relative in closure:
        for target in _navigation_core_targets(CORE / relative):
            if not _target_exists(target, closure):
                missing.append(f"{relative} -> {target}")
    assert not missing, "闭包不自洽，以下导入目标缺失：\n" + "\n".join(
        f"  - {item}" for item in missing
    )


def test_closure_matches_independent_expected():
    """Production closure must equal an independent BFS over the same sources."""
    assert set(_closure()) == _expected_closure()


#: Core consumers under ``tools/`` that are deliberately source-only. Tests are
#: source-only unless explicitly listed in EXTRA_FILES.
NOT_SHIPPED_CORE_CONSUMERS = {
    "tools/vision/detect_soccer_media.py": "离线视觉演示，不随桥部署包发布",
    "tools/run_tests.py": "本地测试入口",
    "tools/vision/verify_rescue_replay.py": "离线视觉回放验证",
}


def test_every_core_consumer_is_declared_or_explained():
    """Hardware/tools entries that import the core must ship or be explained.

    This closes the blind spot where an entry that was never added to
    EXTRA_FILES is invisible to archive-derived checks. Tests are source-only
    unless explicitly listed, so they are exempt by definition.
    """
    builder = _builder()
    extras = set(builder.EXTRA_FILES)
    undeclared = []
    for base in ("hardware", "tools"):
        for path in sorted((PROJECT / base).glob("*.py")):
            relative = f"{base}/{path.name}"
            if not builder.references_navigation_core(path):
                continue
            if relative in extras or relative in NOT_SHIPPED_CORE_CONSUMERS:
                continue
            undeclared.append(relative)
    assert not undeclared, (
        "hardware/tools 入口引用了 navigation_core 但既不在部署包清单、也未被说明；"
        "按 CLAUDE.md 的发布约定加入 EXTRA_FILES，或登记到 "
        "NOT_SHIPPED_CORE_CONSUMERS 并写原因：\n"
        + "\n".join(f"  - {item}" for item in undeclared)
    )


def test_deployment_archive_contains_required_modules(deployment_archive):
    archive, _ = deployment_archive
    with zipfile.ZipFile(archive) as bundle:
        names = set(bundle.namelist())
        manifest = json.loads(bundle.read("manifest.json"))
    prefix = "controllers/sensor_capture/navigation_core/"
    for name in REQUIRED_MODULES:
        assert prefix + name in names, f"部署包缺少 {name}"
    assert "hardware/perception_config.py" in names, (
        "lite2_live 的扁平导入需要 hardware/perception_config.py"
    )
    assert "config/perception.json" in names, (
        "perception_config.load() 需要随包发布标定配置，否则静默退回默认值"
    )
    assert "DEPLOY_LAYOUT.txt" in names
    assert "hardware/replay_lite2_trial.py" in names, (
        "CLAUDE.md 约定离线回放入口随部署包发布"
    )
    assert manifest["unpack_into"] == "<deploy_root>/lite2_sim/"
    # The archive's core set must equal the independent expected closure, not
    # merely contain a hard-coded subset: a regression back to a hand list or a
    # seed-derivation bug must turn red.
    archive_core = {
        name[len(prefix):] for name in names if name.startswith(prefix)
    }
    assert archive_core == _expected_closure(), (
        "部署包的 navigation_core 文件集与独立推导的闭包不一致；"
        "构建器可能退回了手写清单或种子推导有缺口"
    )
    assert not (archive_core & set(OPTIONAL_MODULES)), (
        "归档不应包含未被引用的可选模块：" + ", ".join(sorted(archive_core & set(OPTIONAL_MODULES)))
    )


def test_every_shipped_entry_has_its_core_dependencies(deployment_archive):
    """Every shipped .py entry must find its navigation_core imports in the zip.

    This is the guard against a hand-maintained seed list: a new entry added to
    the archive is scanned directly, whether or not someone added it to SEEDS.
    """
    archive, _ = deployment_archive
    with zipfile.ZipFile(archive) as bundle:
        names = set(bundle.namelist())
    prefix = "controllers/sensor_capture/navigation_core/"
    core_files = {name[len(prefix):] for name in names if name.startswith(prefix)}
    missing = []
    for name in sorted(names):
        if not name.endswith(".py") or name.startswith(prefix):
            continue
        for target in _navigation_core_targets(PROJECT / name):
            if not _target_exists(target, core_files):
                missing.append(f"{name} -> {target}")
    assert not missing, (
        "归档内的入口文件引用了未打包的 navigation_core 模块；"
        "构建器的种子推导或闭包有缺口：\n"
        + "\n".join(f"  - {item}" for item in missing)
    )


def test_no_implicit_dynamic_core_dependencies(deployment_archive):
    """Dynamic navigation_core imports must be declared explicitly (no silent gap)."""
    archive, _ = deployment_archive
    with zipfile.ZipFile(archive) as bundle:
        names = set(bundle.namelist())
    offenders = []
    for name in sorted(names):
        if not name.endswith(".py"):
            continue
        tree = ast.parse((PROJECT / name).read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call) or not node.args:
                continue
            func = node.func
            func_name = func.id if isinstance(func, ast.Name) else (
                func.attr if isinstance(func, ast.Attribute) else ""
            )
            if func_name not in ("import_module", "__import__"):
                continue
            arg = node.args[0]
            if (isinstance(arg, ast.Constant) and isinstance(arg.value, str)
                    and arg.value.startswith("navigation_core")):
                offenders.append(f"{name}:{node.lineno} -> {arg.value}")
    assert not offenders, (
        "随包文件用动态导入引用 navigation_core，闭包无法静态证明其完整性；"
        "请改为显式 import（种子推导只解析 Import/ImportFrom，不会处理动态调用）：\n"
        + "\n".join(f"  - {item}" for item in offenders)
    )


def test_exported_core_consumers_import_in_isolated_interpreter(deployment_archive):
    archive, scratch = deployment_archive
    extracted = scratch / "extracted"
    with zipfile.ZipFile(archive) as bundle:
        bundle.extractall(extracted)
    sensor_capture = extracted / "controllers" / "sensor_capture"
    script = (
        "import sys; sys.path.insert(0, r'{path}'); "
        "import navigation_core; "
        "import navigation_core.control; "
        "import navigation_core.session; "
        "import navigation_core.course; "
        "import navigation_core.terrain; "
        "import navigation_core.evaluation; "
        "import navigation_core.exploration_adapters; "
        "import navigation_core.controller_adapter; "
        "print('ok')"
    ).format(path=sensor_capture)
    result = subprocess.run(
        [sys.executable, "-I", "-c", script],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert result.returncode == 0, result.stderr
    assert "ok" in result.stdout


def test_shipped_replay_tool_imports_from_archive(deployment_archive):
    """The archive ships replay_navigation.py; it must run from the extracted root."""
    archive, scratch = deployment_archive
    extracted = scratch / "extracted_tool"
    with zipfile.ZipFile(archive) as bundle:
        bundle.extractall(extracted)
    result = subprocess.run(
        [sys.executable, "-I", str(extracted / "tools" / "replay_navigation.py"), "--help"],
        capture_output=True,
        text=True,
        timeout=60,
        cwd=str(extracted),
    )
    assert result.returncode == 0, result.stderr


def _flat_imports(tree):
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                yield alias.name.split(".")[0]
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            yield node.module.split(".")[0]


def test_hardware_flat_imports_are_bundled(deployment_archive):
    """Transitively check every shipped hardware module's local imports."""
    archive, _ = deployment_archive
    with zipfile.ZipFile(archive) as bundle:
        names = set(bundle.namelist())
    hardware = PROJECT / "hardware"
    shipped = {
        name[len("hardware/"):]
        for name in names
        if name.startswith("hardware/") and name.endswith(".py")
    }
    missing = set()
    visited = set()
    frontier = list(shipped)
    while frontier:
        name = frontier.pop()
        if name in visited:
            continue
        visited.add(name)
        tree = ast.parse((hardware / name).read_text(encoding="utf-8"))
        for module in _flat_imports(tree):
            candidate = module + ".py"
            if not (hardware / candidate).is_file():
                continue
            if candidate not in shipped:
                missing.add(f"{name} -> {candidate}")
            else:
                frontier.append(candidate)
    assert not missing, (
        "部署包缺少已发布 hardware 模块的本地依赖（手写清单回归）：\n"
        + "\n".join(f"  - {item}" for item in sorted(missing))
    )