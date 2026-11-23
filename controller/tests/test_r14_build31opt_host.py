"""Build 31opt (owner msg 96, optimisation pass; flash QIO taken out again, OPT.md section 5): source checks of the R14_TEST_OPT test configuration, and, when a
build directory of it exists (build-r14-opt), checks of the sdkconfig IDF generated from it.

What the pass may change: Bluetooth off, flash DIO at 80 MHz kept (QIO taken out), CPU pinned at 240 MHz with power management off, IDF
log strings above INFO compiled out, no certificate bundle, a read-only COM:SYS? report, an " opt=1 ble=0" tag on
COM:BUILD?. What it must not change: every safety option (watchdogs, brownout, memory protection, stack canary,
assertions, panic reboot), the compiler level, the FreeRTOS tick, and build 31 itself without -DR14_TEST_OPT=ON."""
import re, unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OPT = ROOT / "sdkconfig.defaults.r14opt"
SAFETY = ("CONFIG_ESP_TASK_WDT", "CONFIG_ESP_INT_WDT", "CONFIG_ESP_BROWNOUT", "CONFIG_ESP_SYSTEM_MEMPROT",
          "CONFIG_FREERTOS_CHECK_STACKOVERFLOW", "CONFIG_COMPILER_STACK_CHECK", "CONFIG_COMPILER_OPTIMIZATION",
          "CONFIG_ESP_SYSTEM_PANIC", "CONFIG_FREERTOS_HZ", "CONFIG_FREERTOS_UNICORE", "CONFIG_ESP_TIMER",
          "CONFIG_RMT_ISR", "CONFIG_GPTIMER", "CONFIG_SPIRAM", "CONFIG_ESP_COREDUMP")


def settings(text):
    out = {}
    for ln in text.splitlines():
        ln = ln.strip()
        m = re.match(r"^(CONFIG_[A-Z0-9_]+)=(.*)$", ln)
        if m: out[m.group(1)] = m.group(2)
        m = re.match(r"^# (CONFIG_[A-Z0-9_]+) is not set$", ln)
        if m: out[m.group(1)] = "n"
    return out


class Build31Opt(unittest.TestCase):
    def setUp(self):
        self.opt = settings(OPT.read_text(encoding="utf-8"))
        self.top = (ROOT / "CMakeLists.txt").read_text(encoding="utf-8")
        self.main = (ROOT / "main" / "CMakeLists.txt").read_text(encoding="utf-8")
        self.rt = (ROOT / "main" / "StepDirRuntime.cpp").read_text(encoding="utf-8")
        self.com = (ROOT / "main" / "R14Commission.cpp").read_text(encoding="utf-8")

    def test_opt_file_sets_the_pass(self):
        want = {"CONFIG_BT_ENABLED": "n", "CONFIG_ESPTOOLPY_FLASHMODE_DIO": "y", "CONFIG_ESPTOOLPY_FLASHFREQ_80M": "y",
                "CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240": "y", "CONFIG_PM_ENABLE": "n", "CONFIG_LOG_MAXIMUM_LEVEL_INFO": "y",
                "CONFIG_MBEDTLS_CERTIFICATE_BUNDLE": "n"}
        self.assertEqual(self.opt, want)

    def test_opt_file_touches_no_safety_option(self):
        for k in self.opt:
            self.assertFalse(k.startswith(SAFETY), k)
        self.assertNotIn("120M", OPT.read_text(encoding="utf-8").replace("120 MHz", ""))

    def test_opt_is_opt_in_and_after_r14test(self):
        self.assertRegex(self.top, r'option\(R14_TEST_OPT "[^"]*" OFF\)')
        i_test = self.top.index("sdkconfig.defaults.r14test")
        i_opt = self.top.index('list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults.r14opt")')
        self.assertLess(i_test, i_opt)
        block = self.top[self.top.index("if(R14_TEST_OPT)"):]
        block = block[:block.index("\nendif()\n", block.index("list(APPEND"))]
        self.assertIn("FATAL_ERROR", block)
        self.assertIn("NOT R14_TEST_NET_OFF", block)

    def test_ble_left_out_only_in_the_opt_image(self):
        self.assertNotRegex(self.main, r"PCB_VERSION=\$\{PCB_VERSION\}\s+ENABLE_DEBUG_UART=1\s+ENABLE_BLE=1")
        self.assertRegex(self.main, r"if\(NOT R14_TEST_OPT\)\s+target_compile_definitions\(\$\{COMPONENT_LIB\} PRIVATE ENABLE_BLE=1\)")
        self.assertRegex(self.main, r"if\(R14_TEST_OPT\)\s+list\(REMOVE_ITEM PRIV_REQS bt esp_wifi esp_netif esp_event esp_eth\)")

    def test_sys_report_is_read_only_and_before_the_commission_parser(self):
        body = self.rt[self.rt.index("static void sys_report()"):]
        body = body[:body.index("\n}\n")]
        for bad in ("nvs_", "xTaskCreate", "gpio_set", "malloc(", "heap_caps_malloc", "Lock", "Take", "r14_commission_"):
            self.assertNotIn(bad, body)
        self.assertIn("esp_clk_cpu_freq()", body)
        self.assertRegex(body, r'#if defined\(CONFIG_ESPTOOLPY_FLASHMODE_QIO\)\s+const char\* fmode="qio";')
        cmd = self.rt[self.rt.index("void controller_profile_command("):]
        self.assertLess(cmd.index('"COM:SYS?"'), cmd.index("r14_commission_command(cmd,source)"))

    def test_build_line_tag(self):
        self.assertIn('net=%d%s', self.com)
        self.assertRegex(self.com, r'#if defined\(R14_TEST_OPT\)\s+constexpr const char\* kR14OptTag=" opt=1 ble=0";\s+#else\s+constexpr const char\* kR14OptTag="";')

    def test_generated_sdkconfig(self):
        sc = ROOT / "build-r14-opt" / "sdkconfig"
        base = ROOT / "build-r14-fixture-absent" / "sdkconfig"
        if not sc.exists():
            self.skipTest("no build-r14-opt build directory")
        s = settings(sc.read_text(encoding="utf-8"))
        for k, v in {"CONFIG_BT_ENABLED": "n", "CONFIG_ESPTOOLPY_FLASHMODE_DIO": "y", "CONFIG_ESPTOOLPY_FLASHMODE": '"dio"',  # QIO out (OPT.md section 5)
                     "CONFIG_ESPTOOLPY_FLASHFREQ": '"80m"', "CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ": "240", "CONFIG_PM_ENABLE": "n",
                     "CONFIG_LOG_MAXIMUM_LEVEL": "3", "CONFIG_ETH_USE_SPI_ETHERNET": "n", "CONFIG_ESP_TASK_WDT_TIMEOUT_S": "5",
                     "CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0": "y", "CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1": "y",
                     "CONFIG_ESP_INT_WDT": "y", "CONFIG_ESP_INT_WDT_TIMEOUT_MS": "300", "CONFIG_ESP_INT_WDT_CHECK_CPU1": "y",
                     "CONFIG_FREERTOS_CHECK_STACKOVERFLOW_CANARY": "y", "CONFIG_COMPILER_OPTIMIZATION_PERF": "y",
                     "CONFIG_COMPILER_OPTIMIZATION_ASSERTIONS_SILENT": "y", "CONFIG_FREERTOS_HZ": "1000",
                     "CONFIG_ESP_SYSTEM_PANIC_PRINT_REBOOT": "y", "CONFIG_ESP_BROWNOUT_DET": "y",
                     "CONFIG_ESP_SYSTEM_MEMPROT_FEATURE": "y", "CONFIG_ESP_SYSTEM_MEMPROT_FEATURE_LOCK": "y",
                     "CONFIG_ESP_TIMER_IN_IRAM": "y", "CONFIG_RMT_ISR_IRAM_SAFE": "y"}.items():
            self.assertEqual(s.get(k), v, k)
        if base.exists():
            b = settings(base.read_text(encoding="utf-8"))
            # every safety option of build 31 is the same in the opt image
            for k, v in b.items():
                if k.startswith(SAFETY) and not k.startswith("CONFIG_SPIRAM"):
                    self.assertEqual(s.get(k), v, k)


if __name__ == "__main__":
    unittest.main()
