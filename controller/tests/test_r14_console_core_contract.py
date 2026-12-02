"""Build 26c: the USB console task may not share a core with the poll-mode step engine.

In poll mode (COM:ENGMODE 1, always set on the bench) engine 0 runs as the task smse_poll, pinned to the core of
the MCPWM interrupt (core 1) at configMAX_PRIORITIES-1, and it never blocks from resume() to stop(). Build 26/26b
pinned InterfaceMonitor (the USB console reader that takes COM:KEEP and COM:STOP) to core 1: from COM:ARM's RESUME
on it got no CPU, the heartbeat ran out after 250 ms and the bench board disarmed HOST_LOST_DISARMED_REFERENCE_KEPT
(2026-11-22 03:38). These checks read the sources only; no port is opened."""

from pathlib import Path
import re
import unittest


MAIN = Path(__file__).resolve().parents[1] / "main"
INCLUDE = Path(__file__).resolve().parents[1] / "include"
RUNTIME = (MAIN / "StepDirRuntime.cpp").read_text(encoding="utf-8")
ENGINE = (INCLUDE / "SharedMcpwmStepEngine.h").read_text(encoding="utf-8")


def pinned_core(source, name):
    """The last argument of the xTaskCreatePinnedToCore call that names the task, with every #if branch kept."""
    at = re.search(r'"%s",\s*/\* name of task' % re.escape(name), source).start()
    start = source.rindex("xTaskCreatePinnedToCore(", 0, at)
    depth, i = 0, start + len("xTaskCreatePinnedToCore")
    while True:
        c = source[i]
        if c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
            if depth == 0:
                break
        i += 1
    body = source[start:i + 1]
    # The core is the argument after the task handle: every number that stands alone before a ')' or a
    # line end at the end of the call, in any preprocessor branch.
    tail = body[body.rindex("/* Task handle */") if "/* Task handle */" in body else 0:]
    code = "\n".join(line.split("//")[0] for line in tail.splitlines())
    return set(re.findall(r"^\s*(\d+)\s*\)?;?\s*(?:/\*.*\*/)?\s*$", code, re.M)), body


class ConsoleCore(unittest.TestCase):
    def test_console_task_is_on_core_0_in_every_profile(self):
        cores, body = pinned_core(RUNTIME, "InterfaceMonitor")
        self.assertEqual(cores, {"0"}, body)

    def test_poll_task_is_pinned_to_the_engine_interrupt_core(self):
        # The premise of the rule above: smse_poll goes where the MCPWM interrupt is, which is core 1.
        self.assertRegex(ENGINE, r'xTaskCreatePinnedToCore\(::_smse_poll_task, "smse_poll".*\n.*esp_intr_get_cpu\(_intr\)\)')

    def test_engine_interrupt_core_is_1(self):
        # GPIOLoop sets the motors up on core 1 (StepDirRuntime.cpp), so the MCPWM interrupt is there.
        cores, _ = pinned_core(RUNTIME, "GPIOLoop")
        self.assertEqual(cores, {"1"})


if __name__ == "__main__":
    unittest.main()
