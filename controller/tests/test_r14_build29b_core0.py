"""Build 29b (gate item G7): the PCNT interrupt is allocated on core 0 (source checks; the plant checks the
behaviour: every pcnt_new_unit is made with the caller on core 0, axis 0's by the r14pcnt0 task)."""
import re, unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class Build29bCore0(unittest.TestCase):
    def setUp(self):
        self.src = (ROOT / "main" / "R14Commission.cpp").read_text(encoding="utf-8")
        self.hdr = (ROOT / "include" / "R14Commission.h").read_text(encoding="utf-8")

    def test_init_makes_the_counter_on_core0(self):
        init = self.src[self.src.index("void r14_commission_init("):]
        init = init[:init.index("\n}\n")]
        self.assertIn("setup_counter_core0()", init)
        self.assertNotRegex(init, r"[^_]setup_counter\(\)")

    def test_core0_task_is_pinned_to_core0(self):
        body = self.src[self.src.index("bool setup_counter_core0()"):]
        body = body[:body.index("\n}\n")]
        self.assertRegex(body, r'xTaskCreatePinnedToCore\(counter_task,"r14pcnt0",\d+,&c,\d+,nullptr,0\)')
        self.assertIn("counter_core==0", body)

    def test_every_pcnt_new_unit_is_on_a_core0_path(self):
        # pcnt_new_unit is called in setup_counter (core-0 task) and pads_open (COM:PADSEL, in the poll
        # task R14IO, pinned to core 0 by R14Hardware.cpp) only.
        funcs = []
        for m in re.finditer(r"pcnt_new_unit\(", self.src):
            head = self.src[:m.start()]
            f = re.findall(r"\n(?:bool|void|int) (\w+)\([^)]*\) \{", head)
            funcs.append(f[-1])
        self.assertEqual(sorted(set(funcs)), ["pads_open", "setup_counter"])
        hw = (ROOT / "main" / "R14Hardware.cpp").read_text(encoding="utf-8")
        self.assertRegex(hw, r'xTaskCreatePinnedToCore\(task,"R14IO",\d+,nullptr,\d+,nullptr,0\)')

    def test_build_number_and_mark(self):
        self.assertIn("kR14CommissionBuild=37;", self.hdr.replace(" ", ""))   # builds 31, 32, 33, 35, 36 and 37 contain 29b (mark b)
        self.assertIn('kR14CommissionMark="b";', self.hdr.replace(" ", ""))
        self.assertIn('commit=%s mark=%s', self.src)


if __name__ == "__main__":
    unittest.main()
