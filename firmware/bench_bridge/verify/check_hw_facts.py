"""Checks every register address, bit position, interrupt number, pin function and ADC channel of the bench bridge hal against ST's own data.

    python firmware\\bench_bridge\\verify\\check_hw_facts.py          (prints one line per fact, exit code 1 if any fact is wrong)

Sources, all local files installed with ST tools (nothing is downloaded, nothing is written):
  SVD     STM32CubeIDE: ...\\STMicroelectronics_CMSIS_SVD\\STM32F407.svd          register addresses, offsets, bit fields, interrupt numbers
  MX      STM32CubeMX:  db\\mcu\\STM32F407V(E-G)Tx.xml, db\\mcu\\IP\\GPIO-STM32F417_gpio_v1_0_Modes.xml   LQFP100 pins, ADC channels, alternate functions
  CMSIS   Keil STM32F4xx_DFP pack: stm32f407xx.h, stm32f4xx_hal_*.h, stm32f4xx_ll_adc.h   IRQ numbers, watchdog keys, PWM mode, ADC sample codes
  CORE    ARM CMSIS pack: core_cm4.h                                                 SysTick, NVIC, DWT, DEMCR
It reads the values of firmware/bench_bridge/hal/regs.h and pins.h by evaluating their macros, so a wrong number there fails here.
A source that is not found is reported as SKIPPED, never as a pass. Standard library only."""
import glob
import os
import re
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.dirname(HERE)
LOCAL = os.environ.get("LOCALAPPDATA", "")


def first(patterns):
    for p in patterns:
        hits = sorted(glob.glob(p))
        if hits:
            return hits[-1]
    return None


SVD_PATH = first([r"C:\ST\STM32CubeIDE_*\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.productdb.debug_*\resources\cmsis\STMicroelectronics_CMSIS_SVD\STM32F407.svd"])
MX_DIR = first([r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeMX\db\mcu"])
DFP = first([os.path.join(LOCAL, r"Arm\Packs\Keil\STM32F4xx_DFP\*")])
CMSIS_CORE = first([os.path.join(LOCAL, r"Arm\Packs\ARM\CMSIS\*\CMSIS\Core\Include\core_cm4.h")])
DEV_H = os.path.join(DFP, r"Drivers\CMSIS\Device\ST\STM32F4xx\Include\stm32f407xx.h") if DFP else None
HAL_INC = os.path.join(DFP, r"Drivers\STM32F4xx_HAL_Driver\Inc") if DFP else None

results = []   # (status, text)


def ok(cond, text):
    results.append(("PASS" if cond else "FAIL", text))


def skip(text):
    results.append(("SKIPPED", text))


# ------------------------------------------------------------------------------------------ our side: a small macro evaluator
IDENT = re.compile(r"[A-Za-z_]\w*")


def strip_comments(t):
    t = re.sub(r"/\*.*?\*/", " ", t, flags=re.S)
    return re.sub(r"//[^\n]*", " ", t)


class Macros:
    def __init__(self, files):
        self.objs, self.funcs = {}, {}
        for f in files:
            text = strip_comments(open(f, encoding="utf-8").read()).replace("\\\n", " ")
            for line in text.splitlines():
                m = re.match(r"\s*#\s*define\s+(\w+)\(([^)]*)\)\s+(.*)$", line)
                if m:
                    self.funcs[m.group(1)] = ([a.strip() for a in m.group(2).split(",") if a.strip()], m.group(3))
                    continue
                m = re.match(r"\s*#\s*define\s+(\w+)\s+(.*)$", line)
                if m:
                    self.objs[m.group(1)] = m.group(2).strip()
        self.funcs["REG32"] = (["a"], "(a)")   # the register accessor: the address is what is compared

    @staticmethod
    def args(text, j):
        depth, k, cur, out = 0, j, "", []
        while k < len(text):
            c = text[k]
            if c == "(":
                depth += 1
                if depth > 1:
                    cur += c
            elif c == ")":
                depth -= 1
                if depth == 0:
                    out.append(cur.strip())
                    return out, k + 1
                cur += c
            elif c == "," and depth == 1:
                out.append(cur.strip())
                cur = ""
            else:
                cur += c
            k += 1
        raise ValueError("unbalanced")

    def expand(self, text, depth=0):
        if depth > 40:
            raise ValueError("macro loop: " + text)
        out, i = "", 0
        while i < len(text):
            m = IDENT.match(text, i)
            if not m:
                out += text[i]
                i += 1
                continue
            name, j = m.group(), m.end()
            if name in self.funcs and text[j:j + 1] == "(":
                a, end = self.args(text, j)
                params, body = self.funcs[name]
                for p, v in zip(params, a):
                    body = re.sub(r"\b" + re.escape(p) + r"\b", "(" + v + ")", body)
                out += "(" + self.expand(body, depth + 1) + ")"
                i = end
            elif name in self.objs:
                out += "(" + self.expand(self.objs[name], depth + 1) + ")"
                i = j
            else:
                out += name
                i = j
        return out

    def value(self, expr):
        t = self.expand(expr)
        t = re.sub(r"\(\s*(uint32_t|uint8_t|int)\s*\)", "", t)
        t = re.sub(r"\b(0[xX][0-9a-fA-F]+|\d+)[uUlL]+\b", r"\1", t)
        return int(eval(t, {"__builtins__": {}}, {}))


M = Macros([os.path.join(FW, "hal", "regs.h"), os.path.join(FW, "pins.h"), os.path.join(FW, "profile.h")])


def ours(expr):
    try:
        return M.value(expr)
    except Exception as e:   # a name that is not defined shows up here
        results.append(("FAIL", "could not evaluate %s: %s" % (expr, e)))
        return None


# ------------------------------------------------------------------------------------------ SVD
svd_root = ET.parse(SVD_PATH).getroot() if SVD_PATH else None
periphs = {p.findtext("name"): p for p in svd_root.iter("peripheral")} if svd_root is not None else {}


def p_base(n):
    p = periphs[n]
    if p.get("derivedFrom") and p.findtext("baseAddress") is None:
        return p_base(p.get("derivedFrom"))
    return int(p.findtext("baseAddress"), 0)


def p_regs(n):
    p = periphs[n]
    if p.get("derivedFrom") and p.find("registers") is None:
        return p_regs(p.get("derivedFrom"))
    return p.find("registers")


def svd_reg(pn, rn):
    for r in p_regs(pn).iter("register"):
        if r.findtext("name") == rn:
            return r
    raise KeyError(pn + "." + rn)


def svd_addr(pn, rn):
    return p_base(pn) + int(svd_reg(pn, rn).findtext("addressOffset"), 0)


def svd_mask(pn, rn, fields):
    r = svd_reg(pn, rn)
    m = 0
    for f in r.iter("field"):
        if f.findtext("name") in fields:
            m |= ((1 << int(f.findtext("bitWidth"))) - 1) << int(f.findtext("bitOffset"), 0)
    return m


def svd_irq(name):
    for p in svd_root.iter("peripheral"):
        for i in p.findall("interrupt"):
            if i.findtext("name") == name:
                return int(i.findtext("value"))
    return None


def read(path):
    return open(path, encoding="utf-8", errors="replace").read() if path and os.path.exists(path) else None


# ------------------------------------------------------------------------------------------ 1. bases and register addresses (SVD)
if not SVD_PATH:
    skip("SVD file not found: no register address, bit or interrupt check was done")
else:
    for macro, pn in [("TIM2_BASE", "TIM2"), ("TIM3_BASE", "TIM3"), ("TIM4_BASE", "TIM4"), ("TIM5_BASE", "TIM5"), ("USART3_BASE", "USART3"), ("I2C1_BASE", "I2C1"),
                      ("IWDG_BASE", "IWDG"), ("ADC1_BASE", "ADC1"), ("RCC_BASE", "RCC")]:
        v = ours(macro)
        ok(v == p_base(pn), "%s = 0x%08X, SVD base of %s = 0x%08X" % (macro, v or 0, pn, p_base(pn)))
    for port, pn in [("PORT_A", "GPIOA"), ("PORT_B", "GPIOB"), ("PORT_C", "GPIOC")]:
        v = ours("GPIO_BASE(%s)" % port)
        ok(v == p_base(pn), "GPIO_BASE(%s) = 0x%08X, SVD base of %s = 0x%08X" % (port, v or 0, pn, p_base(pn)))
    regs = [("RCC_CR", "RCC", "CR"), ("RCC_CFGR", "RCC", "CFGR"), ("RCC_AHB1ENR", "RCC", "AHB1ENR"), ("RCC_APB1ENR", "RCC", "APB1ENR"), ("RCC_APB2ENR", "RCC", "APB2ENR"),
            ("RCC_CSR", "RCC", "CSR"), ("ADC_SR", "ADC1", "SR"), ("ADC_CR2", "ADC1", "CR2"), ("ADC_SMPR1", "ADC1", "SMPR1"), ("ADC_SMPR2", "ADC1", "SMPR2"),
            ("ADC_SQR1", "ADC1", "SQR1"), ("ADC_SQR3", "ADC1", "SQR3"), ("ADC_DR", "ADC1", "DR"), ("ADC_CCR", "C_ADC", "CCR"),
            ("IWDG_KR", "IWDG", "KR"), ("IWDG_PR", "IWDG", "PR"), ("IWDG_RLR", "IWDG", "RLR"), ("IWDG_SR", "IWDG", "SR"),
            ("DBGMCU_APB1_FZ", "DBG", "DBGMCU_APB1_FZ")]
    for g in ("MODER", "OTYPER", "OSPEEDR", "PUPDR", "IDR", "BSRR", "AFRL", "AFRH"):
        regs.append(("GPIO_%s(PORT_B)" % g, "GPIOB", g))
    for tn, base in (("TIM2", "TIM2_BASE"), ("TIM5", "TIM5_BASE")):
        for g, sv in (("CR1", "CR1"), ("DIER", "DIER"), ("SR", "SR"), ("EGR", "EGR"), ("CCMR1", "CCMR1_Output"), ("CCMR2", "CCMR2_Output"), ("CCER", "CCER"),
                      ("CNT", "CNT"), ("PSC", "PSC"), ("ARR", "ARR")):
            regs.append(("TIM_%s(%s)" % (g, base), tn, sv))
        for n in (1, 2, 3, 4):
            regs.append(("TIM_CCR(%s, %d)" % (base, n), tn, "CCR%d" % n))
    for g in ("SR", "DR", "BRR", "CR1"):
        regs.append(("USART_%s(USART3_BASE)" % g, "USART3", g))
    for g in ("CR1", "CR2", "DR", "SR1", "SR2", "CCR", "TRISE"):
        regs.append(("I2C_%s(I2C1_BASE)" % g, "I2C1", g))
    for expr, pn, rn in regs:
        v = ours(expr)
        ok(v == svd_addr(pn, rn), "%s = 0x%08X, SVD %s.%s = 0x%08X" % (expr, v or 0, pn, rn, svd_addr(pn, rn)))

    # ---- 2. bit positions (SVD fields)
    def bits(expr, pn, rn, fields, note=""):
        v = ours(expr)
        e = svd_mask(pn, rn, fields)
        ok(v == e, "%s = 0x%X, SVD %s.%s %s = 0x%X %s" % (expr, v or 0, pn, rn, "|".join(fields), e, note))

    bits("RCC_CR_HSION", "RCC", "CR", ["HSION"]); bits("RCC_CR_HSIRDY", "RCC", "CR", ["HSIRDY"])
    bits("RCC_CFGR_SWS_MASK", "RCC", "CFGR", ["SWS1", "SWS0"])
    bits("RCC_CSR_IWDGRSTF", "RCC", "CSR", ["WDGRSTF"], "(ST's name for the independent watchdog reset flag)"); bits("RCC_CSR_RMVF", "RCC", "CSR", ["RMVF"])
    for macro, f in [("APB1EN_TIM2", "TIM2EN"), ("APB1EN_TIM3", "TIM3EN"), ("APB1EN_TIM4", "TIM4EN"), ("APB1EN_TIM5", "TIM5EN"), ("APB1EN_USART3", "USART3EN"), ("APB1EN_I2C1", "I2C1EN")]:
        bits(macro, "RCC", "APB1ENR", [f])
    bits("APB2EN_ADC1", "RCC", "APB2ENR", ["ADC1EN"])
    bits("DBGMCU_APB1_FZ_IWDG_STOP", "DBG", "DBGMCU_APB1_FZ", ["DBG_IWDEG_STOP"], "(the SVD spells it DBG_IWDEG_STOP; the CMSIS header DBGMCU_APB1_FZ_DBG_IWDG_STOP is bit 12 too)")
    bits("IWDG_SR_PVU", "IWDG", "SR", ["PVU"]); bits("IWDG_SR_RVU", "IWDG", "SR", ["RVU"])
    bits("TIM_CR1_CEN", "TIM5", "CR1", ["CEN"]); bits("TIM_CR1_ARPE", "TIM5", "CR1", ["ARPE"])
    bits("TIM_DIER_UIE", "TIM5", "DIER", ["UIE"]); bits("TIM_SR_UIF", "TIM5", "SR", ["UIF"]); bits("TIM_EGR_UG", "TIM5", "EGR", ["UG"])
    for n in (1, 2, 3, 4):
        bits("TIM_DIER_CCIE(%d)" % n, "TIM5", "DIER", ["CC%dIE" % n])
        bits("TIM_SR_CCIF(%d)" % n, "TIM5", "SR", ["CC%dIF" % n])
        bits("TIM_SR_CCOF(%d)" % n, "TIM5", "SR", ["CC%dOF" % n])
        bits("TIM_CCER_CCE(%d)" % n, "TIM5", "CCER", ["CC%dE" % n])
    bits("TIM_CCMR_OCPE", "TIM5", "CCMR1_Output", ["OC1PE"])
    v = ours("TIM_CCMR_OCM_PWM1")
    f = {x.findtext("name"): (int(x.findtext("bitOffset"), 0), int(x.findtext("bitWidth"), 0)) for x in svd_reg("TIM5", "CCMR1_Output").iter("field")}
    ok(f["OC1M"] == (4, 3) and v >> 4 == 6 and v & 0xF == 0, "TIM_CCMR_OCM_PWM1 = 0x%X: SVD OC1M is at bit %d, %d wide, value 0b110 (PWM mode 1 per RM0090 and HAL TIM_OCMODE_PWM1)" % (v, f["OC1M"][0], f["OC1M"][1]))
    fi = {x.findtext("name"): (int(x.findtext("bitOffset"), 0), int(x.findtext("bitWidth"), 0)) for x in svd_reg("TIM5", "CCMR1_Input").iter("field")}
    ok(ours("TIM_CCMR_ICF(15)") == 15 << fi["IC1F"][0] and fi["IC1F"][1] == 4, "TIM_CCMR_ICF(f) puts the filter at bit %d, %d wide (SVD IC1F)" % fi["IC1F"])
    ok(ours("TIM_CCMR_CCS_TI") == 1 and fi["CC1S"] == (0, 2), "TIM_CCMR_CCS_TI = 01 in CC1S at bit 0, 2 wide (SVD; 01 = TI1 per RM0090)")
    for n in (1, 2, 3):
        ok(ours("TIM_CCER_FIELD(%d)" % n) == 0xF << (4 * (n - 1)), "TIM_CCER_FIELD(%d) covers the four CC%d bits of CCER" % (n, n))
    for g, f in [("PE", "PE"), ("FE", "FE"), ("NF", "NF"), ("ORE", "ORE"), ("RXNE", "RXNE"), ("TXE", "TXE")]:
        bits("USART_SR_" + g, "USART3", "SR", [f])
    for g, f in [("RE", "RE"), ("TE", "TE"), ("RXNEIE", "RXNEIE"), ("TXEIE", "TXEIE"), ("UE", "UE")]:
        bits("USART_CR1_" + g, "USART3", "CR1", [f])
    for g in ("PE", "START", "STOP", "ACK", "POS", "SWRST"):
        bits("I2C_CR1_" + g, "I2C1", "CR1", [g])
    for g, f in [("SB", "SB"), ("ADDR", "ADDR"), ("BTF", "BTF"), ("RXNE", "RxNE"), ("TXE", "TxE"), ("BERR", "BERR"), ("ARLO", "ARLO"), ("AF", "AF"), ("OVR", "OVR"), ("TIMEOUT", "TIMEOUT")]:
        bits("I2C_SR1_" + g, "I2C1", "SR1", [f])
    bits("I2C_SR2_BUSY", "I2C1", "SR2", ["BUSY"])
    bits("ADC_SR_EOC", "ADC1", "SR", ["EOC"]); bits("ADC_CR2_ADON", "ADC1", "CR2", ["ADON"]); bits("ADC_CR2_SWSTART", "ADC1", "CR2", ["SWSTART"])
    bits("ADC_CCR_ADCPRE_MASK", "C_ADC", "CCR", ["ADCPRE"])
    # SQR3 SQ1 is the first conversion: bits 4:0; SQR1 L is the number of conversions - 1 at 23:20 (we write 0 to the whole register)
    ok(svd_mask("ADC1", "SQR3", ["SQ1"]) == 0x1F, "ADC SQR3 SQ1 = bits 4:0: the code writes the channel number to the whole SQR3 register (SQ2.. = 0)")
    ok(svd_mask("ADC1", "SQR1", ["L"]) == 0xF << 20, "ADC SQR1 L = bits 23:20: the code writes 0 (one conversion)")

    # ---- 3. interrupt numbers
    for macro, name in [("IRQ_TIM2", "TIM2"), ("IRQ_TIM3", "TIM3"), ("IRQ_TIM4", "TIM4"), ("IRQ_TIM5", "TIM5"), ("IRQ_USART3", "USART3")]:
        v = ours(macro)
        ok(v == svd_irq(name), "%s = %s, SVD interrupt %s = %s" % (macro, v, name, svd_irq(name)))
    dev = read(DEV_H)
    if dev:
        for macro, name in [("IRQ_TIM2", "TIM2_IRQn"), ("IRQ_TIM5", "TIM5_IRQn"), ("IRQ_USART3", "USART3_IRQn")]:
            m = re.search(name + r"\s*=\s*(\d+)", dev)
            ok(m and ours(macro) == int(m.group(1)), "%s = %s, stm32f407xx.h %s = %s" % (macro, ours(macro), name, m.group(1) if m else "?"))
        m = re.search(r"IRQ_COUNT", "")
        last = max(int(x) for x in re.findall(r"_IRQn\s*=\s*(\d+)", dev))
        ok(ours("IRQ_COUNT") == last + 1, "IRQ_COUNT = %d, highest IRQ number in stm32f407xx.h is %d (vector table length)" % (ours("IRQ_COUNT"), last))
    else:
        skip("stm32f407xx.h not found: IRQ numbers checked against the SVD only")

# ------------------------------------------------------------------------------------------ 4. ST header and HAL: keys, prescaler, PWM mode, sample codes
hal_iwdg = read(os.path.join(HAL_INC, "stm32f4xx_hal_iwdg.h")) if HAL_INC else None
if hal_iwdg:
    for macro, name in [("IWDG_KEY_START", "IWDG_KEY_ENABLE"), ("IWDG_KEY_ACCESS", "IWDG_KEY_WRITE_ACCESS_ENABLE"), ("IWDG_KEY_RELOAD", "IWDG_KEY_RELOAD")]:
        m = re.search(r"define\s+" + name + r"\s+(0x[0-9A-Fa-f]+)", hal_iwdg)
        ok(m and ours(macro) == int(m.group(1), 16), "%s = 0x%04X, HAL %s = %s" % (macro, ours(macro), name, m.group(1) if m else "?"))
    ok(re.search(r"IWDG_PRESCALER_32\s+\(IWDG_PR_PR_1 \| IWDG_PR_PR_0\)", hal_iwdg) is not None and ours("IWDG_PR_DIV32") == 3,
       "IWDG_PR_DIV32 = 3, HAL IWDG_PRESCALER_32 = PR_1 | PR_0 = 0b011")
else:
    skip("HAL stm32f4xx_hal_iwdg.h not found: watchdog keys and prescaler not checked")
hal_tim = read(os.path.join(HAL_INC, "stm32f4xx_hal_tim.h")) if HAL_INC else None
if hal_tim:
    ok(re.search(r"TIM_OCMODE_PWM1\s+\(TIM_CCMR1_OC1M_2 \| TIM_CCMR1_OC1M_1\)", hal_tim) is not None, "HAL TIM_OCMODE_PWM1 = OC1M_2 | OC1M_1 = 0b110 (matches TIM_CCMR_OCM_PWM1)")
    ok(re.search(r"TIM_ICSELECTION_DIRECTTI\s+TIM_CCMR1_CC1S_0", hal_tim) is not None, "HAL TIM_ICSELECTION_DIRECTTI = CC1S_0 = 01 (matches TIM_CCMR_CCS_TI)")
ll_adc = read(os.path.join(HAL_INC, "stm32f4xx_ll_adc.h")) if HAL_INC else None
if ll_adc:
    ok(re.search(r"LL_ADC_SAMPLINGTIME_15CYCLES\s+\(ADC_SMPR1_SMP10_0\)", ll_adc) is not None and ours("DC_ADC_SMP_ON") == 1, "DC_ADC_SMP_ON = 1 is 15 ADC cycles (LL_ADC_SAMPLINGTIME_15CYCLES = SMP_0)")
    ok(re.search(r"LL_ADC_SAMPLINGTIME_28CYCLES\s+\(ADC_SMPR1_SMP10_1\)", ll_adc) is not None and ours("DC_ADC_SMP_EMF") == 2, "DC_ADC_SMP_EMF = 2 is 28 ADC cycles (LL_ADC_SAMPLINGTIME_28CYCLES = SMP_1)")
    ok(re.search(r"LL_ADC_CLOCK_SYNC_PCLK_DIV2\s+0x00000000UL", ll_adc) is not None, "ADCPRE = 00 is PCLK / 2 (LL_ADC_CLOCK_SYNC_PCLK_DIV2 = 0): 8 MHz ADC clock at 16 MHz PCLK2")
hal_gpio = read(os.path.join(HAL_INC, "stm32f4xx_hal_gpio.h")) if HAL_INC else None
if hal_gpio:
    ok(all(re.search(p, hal_gpio) for p in [r"define MODE_INPUT\s+\(0x0UL << GPIO_MODE_Pos\)", r"define MODE_OUTPUT\s+\(0x1UL << GPIO_MODE_Pos\)",
                                              r"define MODE_AF\s+\(0x2UL << GPIO_MODE_Pos\)", r"define MODE_ANALOG\s+\(0x3UL << GPIO_MODE_Pos\)", r"define GPIO_MODE_Pos\s+0U"])
       and ours("GPIO_MODE_IN") == 0 and ours("GPIO_MODE_OUT") == 1 and ours("GPIO_MODE_AF") == 2 and ours("GPIO_MODE_ANALOG") == 3,
       "GPIO_MODE_IN/OUT/AF/ANALOG = 0/1/2/3 (HAL MODE_INPUT/OUTPUT/AF/ANALOG, the MODER codes)")
    ok(re.search(r"define OUTPUT_PP\s+\(0x0UL << OUTPUT_TYPE_Pos\)", hal_gpio) is not None and re.search(r"define OUTPUT_OD\s+\(0x1UL << OUTPUT_TYPE_Pos\)", hal_gpio) is not None
       and ours("GPIO_OTYPE_PP") == 0 and ours("GPIO_OTYPE_OD") == 1, "GPIO_OTYPE_PP/OD = 0/1 (HAL OUTPUT_PP / OUTPUT_OD: 0 push-pull, 1 open drain)")
    ok(re.search(r"GPIO_PULLUP\s+0x00000001U", hal_gpio) is not None and ours("GPIO_PULL_UP") == 1 and ours("GPIO_PULL_NONE") == 0, "GPIO_PULL_NONE/UP = 0/1 (HAL GPIO_NOPULL, GPIO_PULLUP)")
    ok(re.search(r"GPIO_SPEED_FREQ_HIGH\s+0x00000002U", hal_gpio) is not None and ours("GPIO_SPEED_FAST") == 2, "GPIO_SPEED_FAST = 2 (HAL GPIO_SPEED_FREQ_HIGH = 2, RM0090 'fast speed' = 10)")
if not (hal_iwdg and hal_tim and ll_adc and hal_gpio):
    skip("some HAL headers were not found under the Keil STM32F4xx_DFP pack")

# ------------------------------------------------------------------------------------------ 5. Cortex-M4 core registers
core = read(CMSIS_CORE)
if core:
    scs = int(re.search(r"define\s+SCS_BASE\s+\((0x[0-9A-Fa-f]+)UL\)", core).group(1), 16)
    systick = scs + int(re.search(r"define\s+SysTick_BASE\s+\(SCS_BASE\s*\+\s*(0x[0-9A-Fa-f]+)UL\)", core).group(1), 16)
    nvic = scs + int(re.search(r"define\s+NVIC_BASE\s+\(SCS_BASE\s*\+\s*(0x[0-9A-Fa-f]+)UL\)", core).group(1), 16)
    dwt = int(re.search(r"define\s+DWT_BASE\s+\((0x[0-9A-Fa-f]+)UL\)", core).group(1), 16)
    ok(ours("SYST_CSR") == systick and ours("SYST_RVR") == systick + 4 and ours("SYST_CVR") == systick + 8, "SysTick CTRL/LOAD/VAL = 0x%08X + 0/4/8 (core_cm4.h)" % systick)
    ok(ours("NVIC_ISER(0)") == nvic, "NVIC ISER[0] = 0x%08X (core_cm4.h NVIC_BASE)" % nvic)
    ok(ours("DWT_CTRL") == dwt and ours("DWT_CYCCNT") == dwt + 4, "DWT CTRL/CYCCNT = 0x%08X + 0/4 (core_cm4.h)" % dwt)
    ok(re.search(r"SysTick_CTRL_CLKSOURCE_Pos\s+2U", core) and ours("CORE_SYST_CLKSOURCE") == 4, "SysTick CLKSOURCE = bit 2")
    ok(re.search(r"SysTick_CTRL_TICKINT_Pos\s+1U", core) and ours("CORE_SYST_TICKINT") == 2, "SysTick TICKINT = bit 1")
    ok(re.search(r"SysTick_CTRL_ENABLE_Pos\s+0U", core) and ours("CORE_SYST_ENABLE") == 1, "SysTick ENABLE = bit 0")
    ok(re.search(r"DWT_CTRL_CYCCNTENA_Pos\s+0U", core) and ours("CORE_DWT_CYCCNTENA") == 1, "DWT CYCCNTENA = bit 0")
    dcb = re.search(r"define\s+DCB_BASE\s+\((0x[0-9A-Fa-f]+)UL\)", core)
    trc = re.search(r"DCB_DEMCR_TRCENA_Pos\s+(\d+)U", core)
    if dcb and trc:
        ok(ours("DEMCR") == int(dcb.group(1), 16) + 12 and ours("CORE_DEMCR_TRCENA") == 1 << int(trc.group(1)), "DEMCR = 0x%X + 0xC, TRCENA = bit %s (core_cm4.h / core_armv7m)" % (int(dcb.group(1), 16), trc.group(1)))
    else:
        skip("DCB_BASE or TRCENA not found in core_cm4.h")
else:
    skip("core_cm4.h not found: SysTick, NVIC, DWT and DEMCR not checked")

# ------------------------------------------------------------------------------------------ 6. pins: LQFP100 position, signal, alternate function, ADC channel (CubeMX database)
mx_xml = os.path.join(MX_DIR, "STM32F407V(E-G)Tx.xml") if MX_DIR else None
gpio_xml = os.path.join(MX_DIR, "IP", "GPIO-STM32F417_gpio_v1_0_Modes.xml") if MX_DIR else None
pin_positions = {}
if mx_xml and os.path.exists(mx_xml) and gpio_xml and os.path.exists(gpio_xml):
    root = ET.parse(mx_xml).getroot()
    ns = {"m": root.tag.split("}")[0].strip("{")}
    pins = {}
    for p in root.findall("m:Pin", ns):
        nm = re.split(r"[ -]", p.get("Name"))[0]
        pins[nm] = (int(p.get("Position")), [s.get("Name") for s in p.findall("m:Signal", ns)])
    groot = ET.parse(gpio_xml).getroot()
    gns = {"m": groot.tag.split("}")[0].strip("{")}
    afs = {}
    for gp in groot.findall("m:GPIO_Pin", gns):
        for ps in gp.findall("m:PinSignal", gns):
            for v in ps.findall(".//m:PossibleValue", gns):
                mm = re.match(r"GPIO_AF(\d+)_", v.text or "")
                if mm:
                    afs[(gp.get("Name"), ps.get("Name"))] = int(mm.group(1))
    letter = "ABCDEFGHI"

    def pin_name(port_macro, pin_macro):
        return "P%s%d" % (letter[ours(port_macro)], ours(pin_macro))

    def pin_check(prefix, signal, af=True, kind=""):
        name = pin_name(prefix + "_PORT", prefix + "_PIN")
        if name not in pins:
            ok(False, "%s: pin %s does not exist in the LQFP100 package" % (prefix, name))
            return
        pos, sigs = pins[name]
        pin_positions[name] = pos
        ok(signal in sigs, "%s = %s (LQFP100 pin %d): CubeMX lists signal %s on it" % (prefix, name, pos, signal))
        if af:
            want = afs.get((name, signal))
            have = ours(prefix + "_AF")
            ok(want is not None and want == have, "%s_AF = %s, CubeMX alternate function of %s on %s = %s" % (prefix, have, signal, name, want))

    for pref, sig in [("PIN_ESC", "TIM5_CH3"), ("PIN_DC_PWM", "TIM5_CH3"), ("PIN_SPEED", "TIM2_CH1"), ("PIN_UART_TX", "USART3_TX"), ("PIN_UART_RX", "USART3_RX"),
                      ("PIN_I2C_SCL", "I2C1_SCL"), ("PIN_I2C_SDA", "I2C1_SDA")]:
        pin_check(pref, sig)
        timer = sig.split("_")[0]
        if timer.startswith("TIM") and pref + "_TIM" in M.objs:
            ok(ours(pref + "_TIM") == p_base(timer), "%s_TIM = %s base 0x%08X, matches the timer of signal %s" % (pref, timer, ours(pref + "_TIM"), sig) if SVD_PATH else "")
            ch = int(sig[-1])
            ok(ours(pref + "_CH") == ch, "%s_CH = %d, channel of %s" % (pref, ours(pref + "_CH"), sig))
            ok(svd_mask(timer, "CNT", ["CNT_H"]) != 0 if SVD_PATH else True, "%s is a 32 bit timer (CNT_H exists in the SVD): the code counts in 1/16 us" % timer)
    for pref, ch in [("PIN_ADC_BUS", 8), ("PIN_ADC_CUR", 9), ("PIN_ADC_EMF", 10)]:
        pin_check(pref, "ADC1_IN%d" % ch, af=False)
        ok(ours(pref + "_CH") == ch, "%s_CH = %d, channel number ADC1_IN%d of the pin in CubeMX" % (pref, ours(pref + "_CH"), ch))
    for pref in ["PIN_DC_DIR1", "PIN_DC_DIR2", "PIN_DC_EN", "PIN_OW", "PIN_LED"]:
        pin_check(pref, "GPIO", af=False)
    # pins the owner keeps for another project or needs for debugging and USB: none of them may be used
    reserved = {"PA3", "PA8", "PA10", "PA11", "PA12", "PA13", "PA14", "PA15", "PB3", "PB4"}
    used = set()
    for k in M.objs:
        m = re.match(r"(PIN_\w+)_PORT$", k)
        if m and (m.group(1) + "_PIN") in M.objs:
            used.add(pin_name(k, m.group(1) + "_PIN"))
    ok(not (used & reserved), "no reserved pin is used (PA3 PA8 PA10 PA11 PA12 PA13 PA14 PA15 PB3 PB4); pins in pins.h: %s" % " ".join(sorted(used)))
    ok(pins["PA13"][1].count("SYS_JTMS-SWDIO") == 1 and pins["PA14"][1].count("SYS_JTCK-SWCLK") == 1 and "SYS_JTDO-SWO" in pins["PB3"][1],
       "PA13 = SWDIO, PA14 = SWCLK, PB3 = JTDO/SWO in CubeMX (reasons to avoid them)")
    root_text = open(mx_xml, encoding="utf-8").read()
    ok("<Die>DIE413</Die>" in root_text, "CubeMX: STM32F407V(E-G)Tx is die DIE413, device ID 0x413 of the owner's board")
else:
    skip("CubeMX database not found: pins, alternate functions and ADC channels not checked")

# ------------------------------------------------------------------------------------------ report
width = max(len(t) for _, t in results) if results else 0
counts = {"PASS": 0, "FAIL": 0, "SKIPPED": 0}
for st, text in results:
    counts[st] += 1
    if st != "PASS" or "-v" in sys.argv or "--list" in sys.argv:
        print("%-8s %s" % (st, text))
print("sources: SVD=%s | CubeMX=%s | DFP=%s | core=%s" % (SVD_PATH, MX_DIR, DFP, CMSIS_CORE))
if pin_positions:
    print("LQFP100 positions: " + ", ".join("%s=%d" % kv for kv in sorted(pin_positions.items())))
print("facts checked: %d passed, %d failed, %d skipped" % (counts["PASS"], counts["FAIL"], counts["SKIPPED"]))
sys.exit(1 if counts["FAIL"] else 0)
