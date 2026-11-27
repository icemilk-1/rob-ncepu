"""架构边界回归：依赖方向、sys.path 副作用与 navigation_core 导出完整性。

本模块只做 AST 静态分析，不导入任何产品模块，也不依赖 pytest fixture，
因此可以在任意工作目录下快速运行（目标 < 2 秒）。

规则（Phase 0，ratchet 只挡新增）：
1. navigation_core 不得导入上位机、机载、硬件或基准包；
2. 产品包（host_ui/app、lite2_sim/onboard、lite2_sim/hardware、navigation_core）
   不得导入 tests / tools / scripts / navigation_benchmark；
3. 非入口库模块不得在 import 时修改 sys.path（含别名、extend 与切片赋值）；
4. navigation_core/__init__.py 的包内绝对导入目标必须存在；
5. 不得用长路径 lite2_sim.controllers.sensor_capture.navigation_core 导入核心，
   否则同一模块会有两个身份。
"""

from __future__ import annotations

import ast
import os
from functools import lru_cache
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
NAVIGATION_CORE_DIR = (
    REPO_ROOT / "lite2_sim" / "controllers" / "sensor_capture" / "navigation_core"
)

#: 扫描排除目录。tmp/tmp_test 是本地临时脚本，dist 是发布快照，
#: 其余为外部工作区、裁剪文档、历史基准结果和 venv。
_EXCLUDED_DIR_NAMES = frozenset({
    ".git",
    "__pycache__",
    ".pytest_cache",
    ".ruff_cache",
    "dist",
    "tmp",
    "tmp_test",
    "ros1_ws",
    "airace-nav2-rosbags",
    "docs",
    "research",
})
_EXCLUDED_DIR_PREFIXES = (".venv",)

#: navigation_core 不得出现的外部依赖前缀（包方向：核心不得反向依赖产品）。
_CORE_FORBIDDEN_PREFIXES = (
    "host_ui",
    "lite2_sim.onboard",
    "lite2_sim.hardware",
    "navigation_benchmark",
)

#: 产品包目录（相对仓库根）。规则 2 只作用于这些目录下的模块。
_PRODUCT_DIR_PREFIXES = (
    ("host_ui", "app"),
    ("lite2_sim", "onboard"),
    ("lite2_sim", "hardware"),
    ("lite2_sim", "controllers", "sensor_capture", "navigation_core"),
)

#: 产品代码不得导入的 tests/tools/scripts/benchmark 前缀。
_FORBIDDEN_PRODUCT_IMPORT_PREFIXES = (
    "tests",
    "tools",
    "host_ui.tests",
    "host_ui.tools",
    "lite2_sim.tests",
    "lite2_sim.tools",
    "lite2_sim.scripts",
    "navigation_benchmark",
)

#: 入口目录：位于这些目录下的模块允许在模块级调整 sys.path。
_ENTRY_DIR_PREFIXES = (
    ("host_ui", "tests"),
    ("host_ui", "tools"),
    ("lite2_sim", "tests"),
    ("lite2_sim", "tools"),
    ("lite2_sim", "scripts"),
    ("scripts",),
    ("navigation_benchmark",),
)

#: 入口脚本：以 python file.py / systemd 方式运行，模块级路径注入是可接受模式。
_ENTRY_FILES = frozenset({
    "host_ui/run.py",
    "host_ui/desktop.py",
    "host_ui/unified_desktop.py",
    "host_ui/onboard_terminal.py",
    "lite2_sim/hardware/lite2_live.py",
    "lite2_sim/hardware/replay_lite2_trial.py",
    "lite2_sim/hardware/run_lite2_trial.py",
})

#: 当前无法立即修复的既有违规。键为 (相对路径, 操作)，不绑定行号——
#: 行号会随其他工作流的改动漂移，绑定行号会让白名单既误报又漏报。
KNOWN_SYS_PATH_VIOLATIONS: dict[tuple[str, str], str] = {
    ("host_ui/app/nav.py", "insert"): (
        "原因：host_ui.app.nav 在 import 时需要以顶层包名导入 navigation_core，"
        "目前把 lite2_sim/controllers/sensor_capture 注入 sys.path。"
        "TODO(Phase 1)：改为打包/安装后由入口统一设置导入路径，"
        "删除库模块内的 sys.path 注入。"
    ),
}

_LONG_PATH_CORE = "lite2_sim.controllers.sensor_capture.navigation_core"

#: 同一能力的多份实现登记表（路线图 §5 规则 5）。
#: 每一条要么只剩一份实现，要么在这里登记“为什么保留第二份”和退役条件。
#: 已核实（2026-11-23）：下列各组都跑在不同的发布物/轨道上，不能直接合并；
#: 合并前必须先有 shadow 对照证据，否则会改变行为。
DUPLICATE_IMPLEMENTATIONS: dict[str, dict] = {
    "frontier-exploration": {
        "production": "lite2_sim/controllers/sensor_capture/navigation_core/unified_frontier.py",
        "alternatives": (
            "host_ui/app/explore.py",
        ),
        "reason": (
            "共享核心是默认路径；host_ui/app/explore.py 是 shared_core_enabled=false "
            "的回退实现。退役条件：回退实现经 shadow 对照后删除。"
        ),
    },
    "a-star-planning": {
        "production": "lite2_sim/controllers/sensor_capture/navigation_core/planner.py",
        "alternatives": ("host_ui/app/nav.py",),
        "reason": (
            "host 侧的 plan_path 带障碍膨胀与视线简化，PlanResult 字段与核心同名不同义；"
            "两者接口不同，不能直接互换。退役条件：统一 PlanResult 契约并有对照用例。"
        ),
    },
    "pose-composition": {
        "production": "lite2_sim/hardware/onboard_ros_ingress.py",
        "alternatives": (
            "host_ui/app/transports/ssh_ros_stream.py",
            "host_ui/app/transports/ros1.py",
        ),
        "reason": (
            "三处分别运行在机载 ROS ingress、机载 SSH 代发脚本、上位机 SSH 回退，"
            "是不同发布物中的独立文件，无法共享同一个可执行实现。"
            "退役条件：三端改由同一个随包发布的模块提供位姿合成。"
        ),
    },
    "vendor-protocol": {
        "production": "lite2_sim/hardware/vendor_protocol.py",
        "alternatives": ("host_ui/app/protocol.py",),
        "reason": (
            "桥侧（机器人 Python）与上位机 Windows 侧各自发布，逐字节兼容由两侧测试守护。"
            "退役条件：部署包能携带同一份编解码模块，且两侧导入路径不再跨包。"
        ),
    },
    "exploration-defaults": {
        "production": "host_ui/app/config.py",
        "alternatives": (
            "host_ui/app/explore.py",
            "lite2_sim/controllers/sensor_capture/navigation_core/unified_frontier.py",
        ),
        "reason": (
            "前沿默认参数有三套来源，收敛属 Phase 3 配置 schema 化。"
            "退役条件：DEFAULTS 单一来源，另两处只读取不定义。"
        ),
    },
    "angle-wrap": {
        "production": "host_ui/app/types.py",
        "alternatives": (
            "lite2_sim/controllers/sensor_capture/navigation_core/grid.py",
            "lite2_sim/controllers/sensor_capture/navigation_core/pure_pursuit.py",
        ),
        "reason": (
            "角度归一在包内重复三次，语义一致但分属不同层的纯函数。"
            "退役条件：核心包提供单一 wrap_angle，上层 re-export。"
        ),
    },
}


def _is_excluded_dir(name: str) -> bool:
    return name in _EXCLUDED_DIR_NAMES or name.startswith(_EXCLUDED_DIR_PREFIXES)


def _iter_source_files():
    """遍历仓库内参与治理的 .py 文件，按目录剪枝，保证扫描快速且稳定。"""
    for dirpath, dirnames, filenames in os.walk(REPO_ROOT):
        current = Path(dirpath)
        rel_dir = current.relative_to(REPO_ROOT)
        kept = []
        for name in dirnames:
            if _is_excluded_dir(name):
                continue
            # navigation_benchmark/results 是历史证据，不参与边界扫描。
            if rel_dir.parts[:1] == ("navigation_benchmark",) and name == "results":
                continue
            kept.append(name)
        dirnames[:] = sorted(kept)
        for filename in sorted(filenames):
            if not filename.endswith(".py") or filename.startswith("."):
                continue
            yield current / filename


@lru_cache(maxsize=1)
def _parsed_sources():
    """返回 ((相对路径, AST), ...) 与解析错误列表，进程内缓存。

    入口目录（tests/tools/scripts/benchmark）整体跳过：它们按定义豁免规则 3，
    也不属于规则 1/2/4/5 的产品或核心范围。入口脚本是单个文件，仍会解析，
    再由 _is_entry_file 豁免规则 3。
    """
    parsed = []
    errors = []
    for path in _iter_source_files():
        rel = path.relative_to(REPO_ROOT)
        if _is_under_any_dir(rel, _ENTRY_DIR_PREFIXES):
            continue
        try:
            text = path.read_text(encoding="utf-8-sig")
            tree = ast.parse(text, filename=rel.as_posix())
        except (SyntaxError, UnicodeDecodeError) as exc:
            errors.append(f"{rel.as_posix()}: {exc}")
            continue
        parsed.append((rel, tree))
    return tuple(parsed), tuple(errors)


@lru_cache(maxsize=1)
def _all_parsed_sources():
    """全仓解析（含入口目录），供不受入口豁免约束的规则 1/5 使用。"""
    parsed = []
    for path in _iter_source_files():
        rel = path.relative_to(REPO_ROOT)
        try:
            tree = ast.parse(
                path.read_text(encoding="utf-8-sig"), filename=rel.as_posix()
            )
        except (SyntaxError, UnicodeDecodeError):
            # 其他工作流可能正在编辑入口/临时文件；它们不参与治理结论。
            continue
        parsed.append((rel, tree))
    return tuple(parsed)


def _is_navigation_core_file(rel: Path) -> bool:
    return rel.parts[:4] == (
        "lite2_sim", "controllers", "sensor_capture", "navigation_core",
    )


def _is_product_file(rel: Path) -> bool:
    for prefix in _PRODUCT_DIR_PREFIXES:
        if len(rel.parts) > len(prefix) and rel.parts[:len(prefix)] == prefix:
            return True
    return False


def _is_under_any_dir(rel: Path, prefixes) -> bool:
    for prefix in prefixes:
        if len(rel.parts) > len(prefix) and rel.parts[:len(prefix)] == prefix:
            return True
    return False


def _is_entry_file(rel: Path) -> bool:
    return rel.as_posix() in _ENTRY_FILES or _is_under_any_dir(rel, _ENTRY_DIR_PREFIXES)


def _module_identity(rel: Path) -> tuple[str, bool]:
    """按导入语义推断模块名。

    navigation_core 在运行时是顶层包（sensor_capture 位于 sys.path），
    因此不能把它拼成 lite2_sim.controllers.sensor_capture.navigation_core。
    """
    parts = list(rel.with_suffix("").parts)
    is_package = parts[-1] == "__init__"
    if is_package:
        parts.pop()
    if tuple(parts[:4]) == (
        "lite2_sim", "controllers", "sensor_capture", "navigation_core",
    ):
        parts = parts[3:]
    return ".".join(parts), is_package


def _resolve_import_target(rel: Path, node: ast.ImportFrom) -> str:
    """把 from 导入解析成绝对模块名，相对导入按当前模块的包层级展开。"""
    if node.level == 0:
        return node.module or ""
    module, is_package = _module_identity(rel)
    package = module if is_package else module.rpartition(".")[0]
    parts = package.split(".") if package else []
    climb = node.level - 1
    if climb:
        parts = parts[:-climb] if climb <= len(parts) else []
    if node.module:
        parts.extend(node.module.split("."))
    return ".".join(part for part in parts if part)


def _iter_import_targets(rel: Path, tree: ast.Module):
    """产出 (行号, 绝对模块名)；包含函数体内的惰性导入。

    ``from <pkg> import <name>`` 的 name 既可能是符号也可能是子模块，因此
    同时产出 ``<pkg>.<name>``，避免 ``from lite2_sim import hardware`` 漏检。
    """
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                yield node.lineno, alias.name
        elif isinstance(node, ast.ImportFrom):
            target = _resolve_import_target(rel, node)
            if not target:
                continue
            yield node.lineno, target
            for alias in node.names:
                if alias.name != "*":
                    yield node.lineno, target + "." + alias.name


def _matches_prefix(target: str, prefix: str) -> bool:
    return target == prefix or target.startswith(prefix + ".")


def _dynamic_import_targets(tree: ast.Module):
    """importlib.import_module("x") / __import__("x") 的字面量目标。"""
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
        if isinstance(arg, ast.Constant) and isinstance(arg.value, str):
            yield node.lineno, arg.value


@lru_cache(maxsize=1)
def _benchmark_module_names() -> frozenset[str]:
    """navigation_benchmark 下可被 sys.path 注入后以裸名导入的模块名。"""
    names = set()
    benchmark_dir = REPO_ROOT / "navigation_benchmark"
    if benchmark_dir.is_dir():
        for path in benchmark_dir.rglob("*.py"):
            if "results" in path.relative_to(benchmark_dir).parts:
                continue
            if path.name != "__init__.py":
                names.add(path.stem)
    return frozenset(names)


def _is_test_tool_or_benchmark_import(target: str) -> bool:
    if any(_matches_prefix(target, prefix)
           for prefix in _FORBIDDEN_PRODUCT_IMPORT_PREFIXES):
        return True
    # benchmark 目录被加入 sys.path 后，产品代码可能用裸模块名导入。
    return target.split(".")[0] in _benchmark_module_names()


def _sys_aliases(tree: ast.Module) -> tuple[set[str], set[str]]:
    """收集 sys / sys.path 的导入别名。"""
    sys_names = {"sys"}
    path_names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name == "sys":
                    sys_names.add(alias.asname or "sys")
        elif (isinstance(node, ast.ImportFrom) and node.level == 0
              and node.module == "sys"):
            for alias in node.names:
                if alias.name == "path":
                    path_names.add(alias.asname or "path")
    return sys_names, path_names


def _sys_path_call_kind(node: ast.Call, sys_names, path_names):
    """返回 insert/append/extend，或 None。"""
    func = node.func
    if not isinstance(func, ast.Attribute) or func.attr not in ("insert", "append", "extend"):
        return None
    value = func.value
    if (isinstance(value, ast.Attribute) and value.attr == "path"
            and isinstance(value.value, ast.Name) and value.value.id in sys_names):
        return func.attr
    if isinstance(value, ast.Name) and value.id in path_names:
        return func.attr
    return None


def _is_sys_path_target(target, sys_names, path_names) -> bool:
    """sys.path / path 本身作为赋值目标。"""
    if isinstance(target, ast.Attribute) and target.attr == "path":
        return isinstance(target.value, ast.Name) and target.value.id in sys_names
    return isinstance(target, ast.Name) and target.id in path_names


def _sys_path_assignment_kind(node, sys_names, path_names):
    """返回 assign/slice/setitem，或 None。"""
    targets = []
    if isinstance(node, ast.Assign):
        targets = node.targets
    elif isinstance(node, ast.AugAssign):
        targets = [node.target]
    for target in targets:
        # sys.path += [...] / sys.path = [...]
        if _is_sys_path_target(target, sys_names, path_names):
            return "assign"
        # sys.path[0:0] = [...] / path[:0] = [...]
        if isinstance(target, ast.Subscript) and _is_sys_path_target(
                target.value, sys_names, path_names):
            return "slice"
    return None


def _is_sys_path_setitem(node: ast.Call, sys_names, path_names) -> bool:
    """sys.path.__setitem__(0, value) 形式。"""
    func = node.func
    return (
        isinstance(func, ast.Attribute) and func.attr == "__setitem__"
        and _is_sys_path_target(func.value, sys_names, path_names)
    )


def _module_level_sys_path_calls(tree: ast.Module):
    """只统计模块级（import 时执行）的 sys.path 修改。"""
    sys_names, path_names = _sys_aliases(tree)
    calls = []

    class Visitor(ast.NodeVisitor):
        def __init__(self):
            self.function_depth = 0

        def visit_FunctionDef(self, node):
            self.function_depth += 1
            self.generic_visit(node)
            self.function_depth -= 1

        visit_AsyncFunctionDef = visit_FunctionDef

        def visit_Lambda(self, node):
            self.function_depth += 1
            self.generic_visit(node)
            self.function_depth -= 1

        def visit_Call(self, node):
            if self.function_depth == 0:
                kind = _sys_path_call_kind(node, sys_names, path_names)
                if kind:
                    calls.append((node.lineno, kind))
                elif _is_sys_path_setitem(node, sys_names, path_names):
                    calls.append((node.lineno, "setitem"))
            self.generic_visit(node)

        def _visit_assignment(self, node):
            if self.function_depth == 0:
                kind = _sys_path_assignment_kind(node, sys_names, path_names)
                if kind:
                    calls.append((node.lineno, kind))
            self.generic_visit(node)

        visit_Assign = _visit_assignment
        visit_AugAssign = _visit_assignment

    Visitor().visit(tree)
    return calls


def _module_level_sys_path_violations() -> set[tuple[str, int, str]]:
    parsed, _ = _parsed_sources()
    violations = set()
    for rel, tree in parsed:
        if _is_entry_file(rel):
            continue
        for line, kind in _module_level_sys_path_calls(tree):
            violations.add((rel.as_posix(), line, kind))
    return violations


def _navigation_core_target_exists(target: str) -> bool:
    if target == "navigation_core":
        return (NAVIGATION_CORE_DIR / "__init__.py").is_file()
    if not target.startswith("navigation_core."):
        return False
    parts = target.split(".")[1:]
    base = NAVIGATION_CORE_DIR.joinpath(*parts)
    return base.with_suffix(".py").is_file() or (base / "__init__.py").is_file()


def _init_import_targets(rel: Path, tree: ast.Module):
    """__init__.py 的包内导入目标，含相对导入解析。"""
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                yield node.lineno, alias.name
        elif isinstance(node, ast.ImportFrom):
            target = _resolve_import_target(rel, node)
            if target:
                yield node.lineno, target


def _format_violations(lines) -> str:
    return "\n".join(f"  - {line}" for line in lines)


def test_architecture_scan_covers_repository():
    """扫描必须真的覆盖到产品目录，避免路径算错导致边界检查空转。"""
    parsed, errors = _parsed_sources()
    paths = {rel.as_posix() for rel, _ in parsed}
    for required in (
        "host_ui/app/node.py",
        "host_ui/app/nav.py",
        "lite2_sim/onboard/runtime.py",
        "lite2_sim/controllers/sensor_capture/navigation_core/contracts.py",
    ):
        assert required in paths, f"架构扫描没有覆盖 {required}"
    assert len(parsed) >= 80, f"只扫描到 {len(parsed)} 个文件，路径剪枝可能出错"
    # 其他工作流正在编辑的非治理文件可能暂时无法解析；只对产品/核心文件报错。
    governed_errors = [
        message for message in errors
        if _is_product_file(Path(message.split(":", 1)[0]))
    ]
    assert not governed_errors, (
        "以下产品/核心源文件无法用 AST 解析，架构边界无法评估：\n"
        + _format_violations(governed_errors)
    )


def test_boundary_detector_handles_scope_aliases_and_relative_imports():
    """自检：作用域、别名、切片赋值、子模块展开都必须被识别。"""
    module_level = ast.parse("import sys\nsys.path.insert(0, 'a')\n")
    lazy = ast.parse("import sys\ndef load():\n    sys.path.append('b')\n")
    guarded = ast.parse(
        "import sys\nif __name__ == '__main__':\n    sys.path.append('c')\n"
    )
    assert _module_level_sys_path_calls(module_level) == [(2, "insert")]
    assert _module_level_sys_path_calls(lazy) == []
    # import 时 If 分支会执行，不能因为文件有 __main__ 守卫就整体豁免。
    assert _module_level_sys_path_calls(guarded) == [(3, "append")]

    alias = ast.parse("from sys import path as p\np.extend(['x'])\n")
    assert _module_level_sys_path_calls(alias) == [(2, "extend")]
    sliced = ast.parse("import sys as s\ns.path[0:0] = ['x']\n")
    assert _module_level_sys_path_calls(sliced) == [(2, "slice")]
    assigned = ast.parse("import sys\nsys.path = ['x']\n")
    assert _module_level_sys_path_calls(assigned) == [(2, "assign")]
    augmented = ast.parse("import sys\nsys.path += ['x']\n")
    assert _module_level_sys_path_calls(augmented) == [(2, "assign")]
    setitem = ast.parse("import sys\nsys.path.__setitem__(0, 'x')\n")
    assert _module_level_sys_path_calls(setitem) == [(2, "setitem")]

    dynamic = ast.parse(
        "import importlib\nimportlib.import_module('lite2_sim.hardware')\n"
    )
    assert list(_dynamic_import_targets(dynamic)) == [(2, "lite2_sim.hardware")]

    node = ast.parse("from .types import GridMap").body[0]
    assert _resolve_import_target(Path("host_ui/app/example.py"), node) == "host_ui.app.types"

    core = Path("lite2_sim/controllers/sensor_capture/navigation_core/example.py")
    tree = ast.parse("from lite2_sim import hardware\nfrom host_ui import tests\n")
    targets = {target for _, target in _iter_import_targets(core, tree)}
    assert "lite2_sim.hardware" in targets
    assert "host_ui.tests" in targets


def test_navigation_core_does_not_import_outward():
    """规则 1：navigation_core 不得反向依赖上位机、机载、硬件或基准包。"""
    parsed = _all_parsed_sources()
    violations = []
    for rel, tree in parsed:
        if not _is_navigation_core_file(rel):
            continue
        targets = list(_iter_import_targets(rel, tree))
        targets.extend(_dynamic_import_targets(tree))
        for line, target in targets:
            if any(_matches_prefix(target, prefix) for prefix in _CORE_FORBIDDEN_PREFIXES):
                violations.append(f"{rel.as_posix()}:{line} -> {target}")
    assert not violations, (
        "navigation_core 不得导入 host_ui、lite2_sim.onboard、"
        "lite2_sim.hardware 或 navigation_benchmark，发现越界导入：\n"
        + _format_violations(violations)
    )


def test_product_packages_do_not_import_tests_tools_or_benchmarks():
    """规则 2：产品包不得导入 tests / tools / scripts / navigation_benchmark。"""
    parsed, _ = _parsed_sources()
    violations = []
    for rel, tree in parsed:
        if not _is_product_file(rel):
            continue
        for line, target in _iter_import_targets(rel, tree):
            if _is_test_tool_or_benchmark_import(target):
                violations.append(f"{rel.as_posix()}:{line} -> {target}")
    assert not violations, (
        "产品包（host_ui/app、lite2_sim/onboard、lite2_sim/hardware、"
        "navigation_core）不得导入 tests / tools / scripts / navigation_benchmark，发现：\n"
        + _format_violations(violations)
    )


def test_no_new_module_level_sys_path_side_effects():
    """规则 3：非入口库模块不得在 import 时修改 sys.path（ratchet）。"""
    actual = _module_level_sys_path_violations()
    known_pairs = set(KNOWN_SYS_PATH_VIOLATIONS)
    unexpected = sorted(
        (path, line, kind) for path, line, kind in actual
        if (path, kind) not in known_pairs
    )
    stale = sorted(
        f"{path} -> sys.path.{kind}" for path, kind in known_pairs
        if not any(path == item[0] and kind == item[2] for item in actual)
    )
    assert not unexpected, (
        "发现新的模块级 sys.path 修改。非入口库模块不应在 import 时修改 sys.path；"
        "请改用入口脚本注入路径，或把既有违规登记到 KNOWN_SYS_PATH_VIOLATIONS"
        "（需写原因与 TODO）：\n"
        + _format_violations(
            f"{path}:{line} -> sys.path.{kind}" for path, line, kind in unexpected
        )
    )
    assert not stale, (
        "KNOWN_SYS_PATH_VIOLATIONS 已过期，请删除以下条目（ratchet 只减不增）：\n"
        + _format_violations(stale)
    )
    for key, reason in KNOWN_SYS_PATH_VIOLATIONS.items():
        assert reason.strip(), f"{key} 缺少原因与 TODO"


def test_navigation_core_init_absolute_imports_exist():
    """规则 4：__init__.py 的包内导入目标必须存在（含相对导入）。"""
    init_path = NAVIGATION_CORE_DIR / "__init__.py"
    init_rel = init_path.relative_to(REPO_ROOT)
    tree = ast.parse(
        init_path.read_text(encoding="utf-8-sig"), filename=str(init_path)
    )
    problems = []
    for line, target in _init_import_targets(init_rel, tree):
        # __future__ 是编译器指令；其他外部包不属于本规则。
        if not _matches_prefix(target, "navigation_core"):
            continue
        if not _navigation_core_target_exists(target):
            problems.append(f"navigation_core/__init__.py:{line} -> {target}")
    assert not problems, (
        "navigation_core/__init__.py 的包内导入目标必须是已存在的模块，"
        "否则导出包在 import navigation_core 时会直接失败：\n"
        + _format_violations(problems)
    )


def test_no_long_path_navigation_core_imports():
    """规则 5：核心只能以顶层包名 navigation_core 导入，避免双重模块身份。"""
    parsed = _all_parsed_sources()
    violations = []
    for rel, tree in parsed:
        targets = list(_iter_import_targets(rel, tree))
        targets.extend(_dynamic_import_targets(tree))
        for line, target in targets:
            if _matches_prefix(target, _LONG_PATH_CORE):
                violations.append(f"{rel.as_posix()}:{line} -> {target}")
    assert not violations, (
        "不得用 lite2_sim.controllers.sensor_capture.navigation_core 长路径导入核心；"
        "统一使用顶层 navigation_core，否则同一模块会被加载两次：\n"
        + _format_violations(violations)
    )


def test_duplicate_implementations_are_registered():
    """规则 6：同一能力的多份实现必须登记，且登记的文件必须真实存在。

    新增并行实现而不登记应被评审发现；删除或移动已登记文件则在这里直接失败，
    避免“重复实现清单”随代码漂移而失效。
    """
    missing = []
    unexplained = []
    for capability, entry in DUPLICATE_IMPLEMENTATIONS.items():
        paths = [entry["production"], *entry["alternatives"]]
        for rel in paths:
            if not (REPO_ROOT / rel).is_file():
                missing.append(f"{capability}: {rel}")
        if len(paths) < 2:
            unexplained.append(f"{capability}: 只有一份实现，请从登记表删除")
        if not entry.get("reason", "").strip():
            unexplained.append(f"{capability}: 缺少保留原因与退役条件")
    assert not missing, (
        "重复实现登记表引用了不存在的文件，请同步更新 "
        "DUPLICATE_IMPLEMENTATIONS：\n" + _format_violations(missing)
    )
    assert not unexplained, (
        "重复实现登记表条目不完整：\n" + _format_violations(unexplained)
    )
    assert len(DUPLICATE_IMPLEMENTATIONS) >= 6, (
        "登记表条目少于 6 组，疑似被误删；确需删除请同步更新路线图 §2.2"
    )


def test_runtime_layers_do_not_import_bridge_internals():
    """运行层边界：host 核心不依赖 onboard/桥，onboard 不导入桥内部，桥不导入 host。

    transports/ 是 ROS 适配器例外。相对导入由 ``_iter_import_targets`` 展开，
    因此 ``from ..hardware import bridge_runtime`` 这类写法不能绕过检查。
    host_ui 禁令只覆盖桥运行时文件（lite2_live/bridge_runtime/execution_guard/
    obstacle_guard/obstacle_observation/vendor_protocol）；replay/run 工具将来
    需要 host_ui 时不受此规则限制。
    """
    bridge_internals = (
        "lite2_live",
        "vendor_protocol",
        "bridge_runtime",
        "obstacle_guard",
        "lite2_sim.hardware.lite2_live",
        "lite2_sim.hardware.vendor_protocol",
        "lite2_sim.hardware.bridge_runtime",
        "lite2_sim.hardware.obstacle_guard",
    )
    bridge_runtime_files = frozenset({
        "lite2_sim/hardware/lite2_live.py",
        "lite2_sim/hardware/bridge_runtime.py",
        "lite2_sim/hardware/execution_guard.py",
        "lite2_sim/hardware/obstacle_guard.py",
        "lite2_sim/hardware/obstacle_observation.py",
        "lite2_sim/hardware/vendor_protocol.py",
    })
    rules = (
        ("host_ui/app", ("host_ui/app/transports/",),
         ("lite2_sim.onboard",) + bridge_internals),
        ("lite2_sim/onboard", (), bridge_internals),
    )
    violations = []
    for rel, tree in _all_parsed_sources():
        posix = rel.as_posix()
        forbidden = ()
        for root, excluded, rule_forbidden in rules:
            if posix == root or posix.startswith(root + "/"):
                if not any(posix.startswith(prefix) for prefix in excluded):
                    forbidden = rule_forbidden
                break
        if posix in bridge_runtime_files:
            forbidden = forbidden + ("host_ui",)
        for line, target in _iter_import_targets(rel, tree):
            if any(_matches_prefix(target, prefix) for prefix in forbidden):
                violations.append(f"{posix}:{line} -> {target}")
    assert not violations, (
        "运行层边界被打破：host_ui.app 核心不得依赖 onboard/桥，onboard 不得导入桥内部，"
        "桥运行时不得导入 host_ui。发现：\n" + _format_violations(violations)
    )
