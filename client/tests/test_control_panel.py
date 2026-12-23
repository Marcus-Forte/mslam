"""The run buttons: the RPC each sends, and what a reset does only once the server accepted it."""

import unittest
from unittest import mock

import grpc

from tests import helpers  # noqa: F401  (puts the client directory on sys.path)

from control_panel import RunButtons  # noqa: E402


class RunButtonsTest(unittest.TestCase):
    def setUp(self) -> None:
        self.gui = mock.Mock()
        self.handlers: dict = {}

        def add_button(label: str):
            return mock.Mock(on_click=lambda handler: self.handlers.__setitem__(label, handler))

        self.gui.add_button = add_button
        self.stub = mock.Mock()
        self.resets: list[None] = []
        RunButtons(self.gui, self.stub, lambda: self.resets.append(None))

    def test_each_button_sends_its_rpc(self) -> None:
        for label in ("Start", "Stop", "Reset"):
            with self.assertLogs("control_panel", level="INFO") as logs:
                self.handlers[label](None)
            getattr(self.stub, label).assert_called_once()
            self.assertIn(f"Sent {label} command", logs.output[0])
        self.assertEqual(len(self.resets), 1)

    def test_a_failed_reset_clears_nothing(self) -> None:
        self.stub.Reset.side_effect = grpc.RpcError()
        with self.assertLogs("control_panel", level="ERROR") as logs:
            self.handlers["Reset"](None)
        self.assertIn("Reset RPC failed", logs.output[0])
        self.assertEqual(self.resets, [])


if __name__ == "__main__":
    unittest.main()
