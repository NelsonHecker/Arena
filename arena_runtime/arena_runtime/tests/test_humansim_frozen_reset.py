"""The arena_humansim backend holds its engine crowd for the length of an episode reset (B3-T6, twin-pair starts)."""

from __future__ import annotations

import asyncio
import types

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("arena_humansim_msgs")

from arena_runtime.humans.arena_humansim.arena_humansim import ArenaHumanSimulator
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter


class _ParamsClient:
    """Records the frozen values the adapter sets, answering with a fixed success."""

    def __init__(self, successful: bool = True) -> None:
        self.frozen: list[bool] = []
        self._successful = successful

    async def call_timeout(self, request: SetParametersAtomically.Request) -> types.SimpleNamespace:
        for msg in request.parameters:
            param = Parameter.from_parameter_msg(msg)
            assert param.name == "frozen"
            self.frozen.append(bool(param.value))
        return types.SimpleNamespace(result=types.SimpleNamespace(successful=self._successful, reason="undeclared parameter"))


class _Logger:
    def __init__(self) -> None:
        self.warnings: list[str] = []

    def warning(self, msg: str) -> None:
        self.warnings.append(msg)


def _adapter(client: _ParamsClient) -> ArenaHumanSimulator:
    adapter = object.__new__(ArenaHumanSimulator)
    adapter._set_params_client = client
    adapter._freeze_refused = False
    adapter._logger = _Logger()
    adapter._tick_loop_task = adapter._update_loop_task = adapter._feedback_loop_task = None

    async def idle() -> None:
        await asyncio.Event().wait()

    adapter._interpolation_loop = idle
    adapter._pedestrian_update_loop = idle
    adapter._feedback_loop = idle
    return adapter


def test_reset_freezes_the_crowd_and_episode_start_thaws_it() -> None:
    client = _ParamsClient()
    adapter = _adapter(client)

    async def run() -> None:
        await adapter.pause()
        assert client.frozen == [True]
        assert adapter._feedback_loop_task is None
        await adapter.unpause()
        assert client.frozen == [True, False]
        assert adapter._feedback_loop_task is not None
        await adapter._stop_loops()

    asyncio.run(run())


def test_an_engine_that_cannot_freeze_is_reported_once() -> None:
    adapter = _adapter(_ParamsClient(successful=False))

    async def run() -> None:
        for _ in range(3):
            await adapter.pause()
            await adapter.unpause()
        await adapter._stop_loops()

    asyncio.run(run())
    assert len(adapter._logger.warnings) == 1
    assert "twin runs" in adapter._logger.warnings[0]
