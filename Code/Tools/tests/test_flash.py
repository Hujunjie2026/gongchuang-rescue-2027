"""flash.py 中纯函数的电脑端测试（pytest）。

只测不碰硬件的部分：从 STM32Cube 工具包目录名里挑最新版本。期望值是手写的版本号顺序。
运行：在 Code/Tools 下 ``.venv\\Scripts\\python -m pytest tests``。
"""

from __future__ import annotations

import sys
from pathlib import Path

# 让测试能 import 上一级目录里的 flash.py（pytest 默认不把被测脚本目录放进 sys.path）
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from flash import version_key  # noqa: E402


def test_version_key_orders_numerically_not_lexically() -> None:
    """10.x 要排在 9.x 之后：按数字比较，而不是按字符串比较（字符串比较会把 "10" 排在 "9" 前面）。"""
    names = ["9.4.0", "10.1.0", "14.3.1+st.2", "14.3.1+st.10"]
    assert sorted(names, key=version_key) == ["9.4.0", "10.1.0", "14.3.1+st.2", "14.3.1+st.10"]


def test_version_key_extracts_all_numeric_fields() -> None:
    """"+st.N" 里的 N 也参与比较：同一上游版本的 ST 修订号越大越新。"""
    assert version_key("4.4.0+st.1") == (4, 4, 0, 1)
    assert version_key("2.23.0") == (2, 23, 0)


def test_version_key_without_digits_sorts_first() -> None:
    """不含数字的目录（例如误放的 "latest"）返回空元组，排在所有真实版本之前，不会被选中。"""
    assert sorted(["1.0.0", "latest"], key=version_key) == ["latest", "1.0.0"]


# ---- enter_and_program()：选路与换路逻辑，用记录调用顺序的假实现代替串口和 STM32_Programmer_CLI ----

from flash import enter_and_program  # noqa: E402


class Fake:
    """按预设结果回答的假依赖，并记录被调用的顺序。"""

    def __init__(self, cli_ok: bool, program_results: list[bool]) -> None:
        """
        Args:
            cli_ok: try_cli 的返回值（固件是否确认 reboot boot）。
            program_results: 每次 do_program 依次返回的结果。
        """
        self.cli_ok = cli_ok
        self.program_results = list(program_results)
        self.calls: list[str] = []

    def try_cli(self) -> bool:
        """假的「发 reboot boot」。"""
        self.calls.append("cli")
        return self.cli_ok

    def do_dtr_rts(self) -> None:
        """假的「拨 DTR/RTS」。"""
        self.calls.append("dtr")

    def do_program(self) -> bool:
        """假的「烧录」，按预设顺序返回成败。"""
        self.calls.append("prog")
        return self.program_results.pop(0)

    def run(self, method: str) -> str | None:
        """用本对象的假依赖调用被测函数。"""
        return enter_and_program(method, self.try_cli, self.do_dtr_rts, self.do_program)


def test_auto_uses_cli_when_it_works() -> None:
    """auto：固件确认且烧录成功，就不碰 DTR/RTS。"""
    f = Fake(cli_ok=True, program_results=[True])
    assert f.run("auto") == "reboot boot"
    assert f.calls == ["cli", "prog"]


def test_auto_falls_back_when_firmware_silent() -> None:
    """auto：固件没响应（第一次烧 / 程序崩了），改走 DTR/RTS 再烧。"""
    f = Fake(cli_ok=False, program_results=[True])
    assert f.run("auto") == "DTR/RTS"
    assert f.calls == ["cli", "dtr", "prog"]


def test_auto_falls_back_when_program_fails_after_cli() -> None:
    """auto：固件确认了，但烧录没连上，也要再试一次备用路线。"""
    f = Fake(cli_ok=True, program_results=[False, True])
    assert f.run("auto") == "DTR/RTS"
    assert f.calls == ["cli", "prog", "dtr", "prog"]


def test_cli_only_never_touches_dtr_rts() -> None:
    """--method cli：失败就直接返回 None，绝不拨 DTR/RTS。"""
    f = Fake(cli_ok=False, program_results=[])
    assert f.run("cli") is None
    assert f.calls == ["cli"]


def test_dtr_rts_only_skips_cli() -> None:
    """--method dtr-rts：不发 reboot boot，直接拨线后烧录。"""
    f = Fake(cli_ok=True, program_results=[True])
    assert f.run("dtr-rts") == "DTR/RTS"
    assert f.calls == ["dtr", "prog"]


def test_all_paths_fail_returns_none() -> None:
    """两条路都失败时返回 None，由调用方提示手动接 BOOT0。"""
    f = Fake(cli_ok=True, program_results=[False, False])
    assert f.run("auto") is None
