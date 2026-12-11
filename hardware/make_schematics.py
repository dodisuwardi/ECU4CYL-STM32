"""Skematik detail ECU4CYL (STM32F407) per blok -> PNG."""
import sys
import schemdraw
import schemdraw.elements as elm
import schemdraw.logic as logic

schemdraw.use('matplotlib')
OUT = sys.argv[1] if len(sys.argv) > 1 else '.'
VL, VR = 'top', 'bottom'      # sisi label untuk elemen vertikal: kiri / kanan
BLUE = '#1a5fb4'


def new():
    d = schemdraw.Drawing(show=False)
    d.config(fontsize=11, unit=2.5, lw=1.3)
    return d


def finish(d, fname, title, notes):
    bb = d.get_bbox()
    d += elm.Label().at((bb.xmin, bb.ymax + 1.4)).label(title, fontsize=15, halign='left')
    d += elm.Label().at((bb.xmin, bb.ymin - 1.0)).label(notes, fontsize=9.5, halign='left',
                                                        valign='top', color='#333')
    d.save(f'{OUT}/{fname}', dpi=140)


def gnd(d, at, p=False):
    if p:
        d += elm.GroundChassis().at(at).label('PGND', 'right', fontsize=8)
    else:
        d += elm.Ground().at(at)


def rail(d, at, name):
    d += elm.Vdd().at(at).label(name, fontsize=9)


def ic(at, top_down_left=(), top_down_right=(), top=(), bottom=(), **kw):
    """Ic dengan urutan pin kiri/kanan ditulis dari atas ke bawah."""
    pins = [elm.IcPin(name=n, side='left', anchorname=a) for n, a in reversed(top_down_left)]
    pins += [elm.IcPin(name=n, side='right', anchorname=a) for n, a in reversed(top_down_right)]
    pins += [elm.IcPin(name=n, side='top', anchorname=a) for n, a in top]
    pins += [elm.IcPin(name=n, side='bottom', anchorname=a) for n, a in bottom]
    kw.setdefault('leadlen', 0.6)
    return elm.Ic(pins=pins, **kw).right().at(at)


def heading(d, x, y, txt):
    d += elm.Label().at((x, y)).label(txt, fontsize=12, halign='left', color=BLUE)


# ---------------------------------------------------------------------------
# 1. CATU DAYA
# ---------------------------------------------------------------------------
def sheet_power():
    d = new()
    d += elm.Dot(open=True).at((0, 0)).label('+12V IGN\n(konektor)', 'left')
    d += elm.Fuse().right().label('F1 2A')
    d += elm.Schottky().right().label('D1 SS54\n(reverse pol.)')
    d += (n1 := elm.Dot())
    d += elm.DiodeTVS().down().reverse().label('D2\nSMCJ24A', VR)
    gnd(d, d.here)
    d += elm.Line().right().at(n1.center).length(1.0)
    d += elm.Inductor2().right().label('L1 10µH')
    d += elm.Line().right().length(1.2)
    d += (n2 := elm.Dot())
    d += elm.Label().at((n2.center[0], n2.center[1] + 0.9)).label('V_PROT', fontsize=10, color=BLUE)
    d += elm.Capacitor(polar=True).down().label('C1\n470µF\n35V', VR)
    gnd(d, d.here)
    d += elm.Line().right().at(n2.center).length(1.3)
    d += (nb := elm.Dot())
    d += elm.Line().right().length(1.3)
    d += (n3 := elm.Dot())
    d += elm.Capacitor().down().label('C2\n100nF', VR)
    gnd(d, d.here)
    d += elm.Line().right().at(n3.center).length(1.8)

    u1 = ic(d.here, top_down_left=[('VIN', 'VIN')],
            top_down_right=[('FB', 'FB'), ('OUT', 'OUT')],
            bottom=[('ON/OFF', 'ON'), ('GND', 'GND')],
            edgepadW=2.0, edgepadH=0.8, pinspacing=1.3).anchor('VIN')
    d += u1
    d += elm.Label().at((u1.center[0], u1.center[1] + 1.9)).label('U1  LM2596HVS-5.0', fontsize=11)
    d += elm.Line().down().at(u1.ON).length(0.5)
    gnd(d, d.here)
    d += elm.Line().down().at(u1.GND).length(0.5)
    gnd(d, d.here)
    d += elm.Line().right().at(u1.OUT).length(1.2)
    d += (sw := elm.Dot())
    d += elm.Schottky().down().reverse().label('D3\nSS54', VR)
    gnd(d, d.here)
    d += elm.Inductor2().right().at(sw.center).label('L2 33µH')
    d += elm.Line().right().length(0.8)
    d += (vo := elm.Dot())
    d += elm.Capacitor(polar=True).down().label('C3\n220µF\n16V', VR)
    gnd(d, d.here)
    d += elm.Line().right().at(vo.center).length(2.2)
    d += (v5 := elm.Dot())
    d += elm.Line().right().length(1.0)
    d += elm.Dot(open=True).label('+5V logika\n→ pin 5V board F407VE', 'right')
    d += elm.Wire('-|').at(u1.FB).to(v5.center)

    # LM2931 untuk 5V_SENSOR, dari V_PROT
    d += elm.Line().down().at(nb.center).toy(-6.5)
    d += elm.Line().right().length(1.4)
    d += (c4 := elm.Dot())
    d += elm.Capacitor().down().label('C4\n100nF', VR)
    gnd(d, d.here)
    d += elm.Line().right().at(c4.center).length(1.6)
    u2 = ic(d.here, top_down_left=[('IN', 'IN')], top_down_right=[('OUT', 'OUT')],
            bottom=[('GND', 'GND')], edgepadW=1.2).anchor('IN')
    d += u2
    d += elm.Label().at((u2.center[0], u2.center[1] + 1.6)).label('U2  LM2931AZ-5.0', fontsize=11)
    d += elm.Line().down().at(u2.GND).length(0.5)
    gnd(d, d.here)
    d += elm.Line().right().at(u2.OUT).length(1.4)
    d += (s5 := elm.Dot())
    d += elm.Capacitor(polar=True).down().label('C5\n100µF\n16V', VR)
    gnd(d, d.here)
    d += elm.Line().right().at(s5.center).length(2.2)
    d += elm.Dot(open=True).label('5V_SENSOR\n→ MAP, TPS, Hall', 'right')

    # 3V3A
    d += elm.Dot(open=True).at((0, -12.5)).label('+3V3 board\n(LDO onboard)', 'left')
    d += elm.Inductor().right().label('FB1 ferrite\n600Ω @100MHz')
    d += elm.Line().right().length(1.0)
    d += (a := elm.Dot())
    d += elm.Capacitor().down().label('C6\n10µF', VR)
    gnd(d, d.here)
    d += elm.Line().right().at(a.center).length(2.4)
    d += (a2 := elm.Dot())
    d += elm.Capacitor().down().label('C7\n100nF', VR)
    gnd(d, d.here)
    d += elm.Line().right().at(a2.center).length(1.5)
    d += elm.Dot(open=True).label('3V3A → pull-up NTC (CLT, IAT)', 'right')

    finish(d, '01_catu_daya.png',
           '1. Catu daya: proteksi input, 5 V logika, 5 V sensor, 3V3A',
           'Catatan:\n'
           '• U1 LM2596 paket TO-263-5: 1 VIN, 2 OUT, 3 GND, 4 FB, 5 ON/OFF. ON/OFF ke GND = selalu hidup.\n'
           '• Versi fixed 5.0 V: FB langsung ke output setelah L2.\n'
           '• Injektor dan koil TIDAK lewat F1: dayanya dari EFI main relay dengan fuse sendiri (±15 A).\n'
           '• Ground C1–C3, D2, D3 dan U1 kembali ke PGND dekat konektor; U2, C4–C7 ke SGND.')


# ---------------------------------------------------------------------------
# 2. INPUT TRIGGER
# ---------------------------------------------------------------------------
def sheet_trigger():
    d = new()
    u = ic((0, 0), top_down_left=[('IN1+', 'I1P'), ('IN1−', 'I1N'), ('IN2+', 'I2P'), ('IN2−', 'I2N')],
           top_down_right=[('COUT1', 'O1'), ('', 'X1'), ('COUT2', 'O2'), ('', 'X2')],
           top=[('VCC', 'VCC')], bottom=[('GND', 'GND'), ('MODE*', 'MODE')],
           edgepadW=3.0, pinspacing=1.6)
    d += u
    d += elm.Label().at((u.center[0], u.center[1])).label('U3\nMAX9926', fontsize=11)
    d += elm.Line().up().at(u.VCC).length(0.8)
    d += (vc := elm.Dot())
    d += elm.Line().up().length(0.4)
    rail(d, d.here, '+5V')
    d += elm.Line().right().at(vc.center).length(0.8)
    d += elm.Capacitor().right().label('C10 100nF', 'top')
    d += elm.Line().down().length(0.3)
    gnd(d, d.here)
    d += elm.Line().down().at(u.GND).length(0.5)
    gnd(d, d.here)
    d += elm.Line().down().at(u.MODE).length(0.8)
    d += elm.Label().label('ke GND / VCC sesuai mode\nadaptif di datasheet', 'right', fontsize=8.5)

    for (p, n, nm, rp, rn, cd) in [('I1P', 'I1N', 'CRANK', 'R1', 'R2', 'C11'),
                                   ('I2P', 'I2N', 'CAM', 'R3', 'R4', 'C12')]:
        ap, an = getattr(u, p), getattr(u, n)
        d += elm.Line().left().at(ap).length(1.2)
        d += (dp := elm.Dot())
        d += elm.Resistor().left().label(f'{rp} Rin*', 'top').length(2.6)
        d += elm.Dot(open=True).label(f'{nm}_VR+', 'left')
        d += elm.Line().left().at(an).length(1.2)
        d += (dn := elm.Dot())
        d += elm.Resistor().left().label(f'{rn} Rin*', 'bottom').length(2.6)
        d += elm.Dot(open=True).label(f'{nm}_VR−', 'left')
        d += elm.Capacitor().at(dp.center).to(dn.center).label(f'{cd}\nCd*', VR, fontsize=8.5)

    d += elm.Line().right().at(u.O1).length(1.4)
    d += (o := elm.Dot())
    d += elm.Resistor().up().label('R5\n4.7k', VR).length(1.8)
    rail(d, d.here, '+3V3')
    d += elm.Line().right().at(o.center).length(1.6)
    jp = ic(d.here, top_down_left=[('VR', 'VR'), ('', 'X')], top_down_right=[('OUT', 'OUT'), ('HALL', 'HALL')],
            edgepadW=1.6, pinspacing=1.4).anchor('VR')
    d += jp
    d += elm.Label().at((jp.center[0], jp.center[1] + 1.5)).label('JP1 (pilih)', fontsize=9.5)
    d += elm.Line().right().at(jp.OUT).length(0.8)
    d += elm.Resistor().right().label('R6 100Ω', 'top').length(2.2)
    d += (m := elm.Dot())
    d += elm.Capacitor().down().label('C13\n1nF', VR).length(1.6)
    gnd(d, d.here)
    d += elm.Line().right().at(m.center).length(1.6)
    d += elm.Dot(open=True).label('PE0 (CRANK)\nEXTI0', 'right')

    d += elm.Line().right().at(jp.HALL).length(0.8)
    hy = min(jp.HALL[1] - 5.0, u.GND[1] - 2.5)
    d += elm.Line().down().toy(hy)
    d += (h := elm.Dot())
    d += elm.Schottky().up().at(h.center).length(1.4).label('D4a\nBAT54S', VL, fontsize=8)
    rail(d, d.here, '+3V3')
    d += elm.Schottky().down().reverse().at(h.center).length(1.4).label('D4b', VL, fontsize=8)
    gnd(d, d.here)
    d += elm.Line().right().at(h.center).length(0.6)
    d += elm.Resistor().right().label('R7 1k', 'top').length(2.2)
    d += (hn := elm.Dot())
    d += elm.Capacitor().down().at(hn.center).label('C14\n1nF', VR).length(1.6)
    gnd(d, d.here)
    d += elm.Resistor().up().at(hn.center).label('R8\n4.7k', VR).length(1.8)
    rail(d, d.here, '+3V3')
    d += elm.Line().right().at(hn.center).length(2.0)
    d += elm.Dot(open=True).label('CRANK_HALL\n(sinyal sensor Hall)', 'right')

    d += elm.Line().right().at(u.O2).length(1.4)
    d += elm.Dot()
    d += elm.Resistor().up().label('R9\n4.7k', VR).length(1.5)
    rail(d, d.here, '+3V3')
    d += elm.Line().right().at((u.O2[0] + 1.4, u.O2[1])).length(0.6)
    d += elm.Label().label('→ JP2 → PE1 (CAM)\n   (sama dengan crank)', 'right', fontsize=9.5)

    finish(d, '02_input_trigger.png',
           '2. Input trigger: VR lewat MAX9926, Hall dengan pull-up, jumper pilih VR/Hall',
           'Catatan:\n'
           '• Kabel VR twisted-pair + shield; shield ke SGND hanya di sisi ECU.\n'
           '• * Nilai Rin (R1–R4), Cd (C11, C12) dan koneksi pin mode: ikuti "Typical Application Circuit" '
           'datasheet MAX9926.\n'
           '   Nomor pin fisik juga dari datasheet; di sini hanya nama pin.\n'
           '• Sensor Hall dicatu dari 5V_SENSOR; output open-collector ditarik ke 3V3 oleh R8.\n'
           '• JP1: VR–OUT = sensor VR, HALL–OUT = sensor Hall. Simulator Arduino Nano masuk ke CRANK_HALL.')


# ---------------------------------------------------------------------------
# 3. INPUT ANALOG
# ---------------------------------------------------------------------------
def sheet_analog():
    d = new()

    def chain_div(x, y, src, rtop, rbot, out, clamp, note):
        d.add(elm.Dot(open=True).at((x, y)).label(src, 'left'))
        d.add(elm.Resistor().right().label(rtop, 'top'))
        n = d.add(elm.Dot())
        d.add(elm.Resistor().down().label(rbot, VR))
        gnd(d, d.here)
        d.add(elm.Line().right().at(n.center).length(1.8))
        n2 = d.add(elm.Dot())
        d.add(elm.Capacitor().down().label('100nF', VR))
        gnd(d, d.here)
        d.add(elm.Line().right().at(n2.center).length(1.8))
        if clamp:
            n3 = d.add(elm.Dot())
            d.add(elm.Schottky().up().length(1.3).label('BAT54S', VR, fontsize=8))
            rail(d, d.here, '+3V3')
            d.add(elm.Schottky().down().reverse().at(n3.center).length(1.3))
            gnd(d, d.here)
            d.add(elm.Line().right().at(n3.center).length(1.5))
        d.add(elm.Dot(open=True).label(out, 'right'))
        d.add(elm.Label().at((x, y - 4.6)).label(note, fontsize=9.5, halign='left', color='#333'))

    def chain_ntc(x, y):
        d.add(elm.Dot(open=True).at((x, y)).label('CLT_SIG / IAT_SIG\n(NTC ke SGND)', 'left'))
        d.add(elm.Line().right().length(1.2))
        n = d.add(elm.Dot())
        d.add(elm.Resistor().up().label('2.49k\n0.1%', VR).length(2.2))
        rail(d, d.here, '3V3A')
        d.add(elm.Resistor().right().at(n.center).label('1k', 'top'))
        n2 = d.add(elm.Dot())
        d.add(elm.Capacitor().down().label('100nF', VR))
        gnd(d, d.here)
        d.add(elm.Line().right().at(n2.center).length(1.8))
        d.add(elm.Dot(open=True).label('PC2 (CLT)\nPC3 (IAT)', 'right'))
        d.add(elm.Label().at((x, y - 4.6)).label('ADC = 4095 × R_NTC / (R_NTC + 2490)\nrasiometrik terhadap 3V3A',
                                                fontsize=9.5, halign='left', color='#333'))

    chain_div(0, 0, 'MAP_SIG / TPS_SIG\n(sensor 0–5 V)', '10k', '18k', 'PC0 (MAP)\nPC1 (TPS)', True,
              '5 V × 18/(10+18) = 3.21 V maks.\nSensor dicatu 5V_SENSOR.')
    chain_ntc(22, 0)
    chain_div(0, -10, 'O2_SIG\n(narrowband 0–1 V)', '10k', '1M', 'PA4 (O2)', False,
              'Wideband 0–5 V: pakai rangkaian MAP (10k/18k).')
    chain_div(22, -10, 'V_PROT\n(+12 V terproteksi)', '47k', '10k', 'PA5 (VBAT)', False,
              '18 V → 3.16 V.  mV = ADC × 4703 / 1024.')

    finish(d, '03_input_analog.png', '3. Input analog ke ADC STM32 (maks 3.3 V)',
           'Catatan:\n'
           '• Satu rangkaian per sensor: MAP dan TPS masing-masing punya divider sendiri, begitu juga CLT dan IAT.\n'
           '• Kapasitor 100 nF sedekat mungkin ke header board MCU. Resistor divider 1%, pull-up NTC 0.1%.\n'
           '• Ground semua sensor ke SGND (pin sensor ground di konektor), bukan ke bodi mobil.')


# ---------------------------------------------------------------------------
# 4. DRIVER LOW-SIDE
# ---------------------------------------------------------------------------
def vnld(d, at, name):
    u = ic(at, top_down_left=[('IN2', 'IN2'), ('IN1', 'IN1')],
           top_down_right=[('DRAIN2', 'D2'), ('DRAIN1', 'D1')],
           bottom=[('SOURCE', 'S')], edgepadW=1.6, edgepadH=1.2, pinspacing=3.2)
    d += u
    d += elm.Label().at((u.center[0], u.center[1] + 2.9)).label(f'{name}  VNLD5090-E', fontsize=11)
    d += elm.Line().down().at(u.S).length(0.5)
    gnd(d, d.here, True)
    return u


def mcu_in(d, anchor, net, rname):
    d += elm.Resistor().left().at(anchor).label(f'{rname} 1k', 'top').length(2.2)
    d += (n := elm.Dot())
    d += elm.Resistor().down().label('10k', VR, fontsize=8.5).length(1.3)
    gnd(d, d.here)
    d += elm.Line().left().at(n.center).length(0.8)
    d += elm.Dot(open=True).label(net, 'left')


def pair_load(d, start, top_el, bot_el, top_lbl, bot_lbl, supply):
    d += elm.Line().right().at(start).length(1.2)
    d += (a := elm.Dot())
    d += elm.Line().up().length(0.75)
    d += top_el.right().label(top_lbl, 'top', fontsize=8.5).length(2.6)
    d += elm.Line().down().length(0.75)
    d += (b := elm.Dot())
    d += elm.Line().down().at(a.center).length(0.75)
    d += bot_el.right().label(bot_lbl, 'bottom', fontsize=8.5).length(2.6)
    d += elm.Line().up().length(0.75)
    d += elm.Line().right().at(b.center).length(1.0)
    d += elm.Dot(open=True).label(supply, 'right', fontsize=9.5)


def sheet_lowside():
    d = new()
    u5 = vnld(d, (0, 0), 'U5')
    mcu_in(d, u5.IN2, 'PD9 INJ_B', 'R21')
    mcu_in(d, u5.IN1, 'PD8 INJ_A', 'R20')
    pair_load(d, u5.D2, elm.Inductor2(loops=3), elm.Inductor2(loops=3), 'INJ2 (12Ω)', 'INJ3 (12Ω)', '+12V_MAIN')
    pair_load(d, u5.D1, elm.Inductor2(loops=3), elm.Inductor2(loops=3), 'INJ1 (12Ω)', 'INJ4 (12Ω)', '+12V_MAIN')

    u7 = vnld(d, (0, -9), 'U7')
    mcu_in(d, u7.IN2, 'PE8 FAN', 'R23')
    mcu_in(d, u7.IN1, 'PE7 PUMP', 'R22')
    pair_load(d, u7.D2, elm.Diode(), elm.Inductor2(loops=3), 'D21 1N4007', 'RL2 coil relay kipas', '+12V_MAIN')
    pair_load(d, u7.D1, elm.Diode(), elm.Inductor2(loops=3), 'D20 1N4007', 'RL1 coil relay pompa', '+12V_MAIN')

    u8 = vnld(d, (0, -18), 'U8')
    mcu_in(d, u8.IN2, 'PE14 CEL', 'R25')
    mcu_in(d, u8.IN1, 'PE5 IDLE (PWM)', 'R24')
    d += elm.Line().right().at(u8.D2).length(1.2)
    d += elm.Lamp().right().label('CEL 12V 2W', 'top', fontsize=8.5).length(2.6)
    d += elm.Line().right().length(1.0)
    d += elm.Dot(open=True).label('+12V_IGN', 'right', fontsize=9.5)
    pair_load(d, u8.D1, elm.Schottky(), elm.Inductor2(loops=3), 'D22 SS34', 'Idle valve 2 kawat', '+12V_MAIN')

    finish(d, '04_driver_lowside.png',
           '4. Driver low-side VNLD5090-E: injektor, relay, idle valve, CEL',
           'Catatan:\n'
           '• U6 (INJ_3 = PD10, INJ_4 = PD11) sama persis dengan U5, cadangan untuk full-sequential (1 injektor/channel).\n'
           '• VNLD5090 punya clamp internal ±41 V, jadi injektor menutup cepat; injektor TIDAK diberi dioda flyback.\n'
           '• Relay dan idle valve tetap diberi dioda: arus coil berputar ulang lewat dioda (katoda ke +12V).\n'
           '• Pull-down 10k: semua output OFF saat MCU reset/boot.  SOURCE + exposed pad ke PGND, jalur ≥ 2 mm.\n'
           '• Nama pin saja; cek nomor pin fisik di datasheet VNLD5090-E.')


# ---------------------------------------------------------------------------
# 5. IGNITION
# ---------------------------------------------------------------------------
def sheet_ignition():
    d = new()
    heading(d, -4, 2.8, 'Opsi A — koil dengan igniter internal (input IGT 5 V)')
    d += elm.Dot(open=True).at((-2, 0)).label('PD12\nIGN_A', 'left')
    d += elm.Resistor().right().label('R30 1k', 'top').length(2.2)
    d += (n := elm.Dot())
    d += elm.Resistor().down().label('10k', VR, fontsize=8.5).length(1.4)
    gnd(d, d.here)
    d += elm.Line().right().at(n.center).length(1.0)
    d += logic.Buf().right().label('U9 74AHCT125', 'bottom', fontsize=9)
    d += elm.Resistor().right().label('R31 100Ω', 'top').length(2.4)
    d += elm.Line().right().length(0.8)
    coil = ic(d.here, top_down_left=[('IGT', 'IGT')], top=[('+B', 'B')], bottom=[('GND', 'G')],
              edgepadW=1.8).anchor('IGT')
    d += coil
    d += elm.Label().at((coil.center[0] + 2.4, coil.center[1])).label('Koil + igniter\nsilinder 1 dan 4',
                                                                       fontsize=9.5, halign='left')
    d += elm.Line().up().at(coil.B).length(0.5)
    rail(d, d.here, '+12V_MAIN')
    d += elm.Line().down().at(coil.G).length(0.5)
    gnd(d, d.here, True)

    y = -9
    heading(d, -4, y + 3.6, 'Opsi B — koil polos 2 kawat (wasted spark, IGBT)')
    d += elm.Dot(open=True).at((-2, y)).label('PD12\nIGN_A', 'left')
    d += elm.Resistor().right().label('R32 1k', 'top').length(2.2)
    d += (n := elm.Dot())
    d += elm.Resistor().down().label('10k', VR, fontsize=8.5).length(1.4)
    gnd(d, d.here)
    d += elm.Line().right().at(n.center).length(1.0)
    d += logic.Buf().right().label('U10 TC4427', 'bottom', fontsize=9)
    d += elm.Resistor().right().label('R33 47Ω', 'top').length(2.2)
    d += (g := elm.Dot())
    d += elm.Resistor().down().label('R34\n10k', VR, fontsize=8.5).length(1.6)
    gnd(d, d.here, True)
    d += elm.Line().right().at(g.center).length(1.0)
    q = elm.IgbtN().anchor('base')
    d += q
    d += elm.Label().at((q.center[0] + 1.0, q.center[1] - 0.9)).label('Q1\nISL9V3040D3S', fontsize=9.5, halign='left')
    d += elm.Line().down().at(q.emitter).length(0.6)
    gnd(d, d.here, True)
    d += elm.Line().up().at(q.collector).length(0.8)
    d += (cm := elm.Dot())
    d += elm.Label().at((cm.center[0] - 0.3, cm.center[1])).label('COIL−', fontsize=8.5, halign='right')
    xf = elm.Transformer(t1=4, t2=8).right().anchor('p2').at(cm.center)
    d += xf
    d += elm.Label().at((xf.s1[0] + 2.6, (xf.s1[1] + xf.s2[1]) / 2)).label('T1\nkoil 1/4', fontsize=9.5, halign='left')
    d += elm.Line().up().at(xf.p1).length(0.6)
    rail(d, d.here, '+12V_MAIN')
    d += elm.Line().right().at(xf.s1).length(1.2)
    d += elm.Dot(open=True).label('Busi 1', 'right')
    d += elm.Line().right().at(xf.s2).length(1.2)
    d += elm.Dot(open=True).label('Busi 4', 'right')

    finish(d, '05_ignition.png',
           '5. Ignition, channel IGN_A (IGN_B = PD13 identik, untuk koil 2 dan 3)',
           'Catatan:\n'
           '• Output HIGH = dwell (koil mengisi), turun ke LOW = percikan.\n'
           '• Pull-down 10k di input buffer: koil tidak mengisi saat MCU reset atau belum boot.\n'
           '• U9 74AHCT125 dicatu 5 V (menerima logika 3.3 V), pin OE aktif LOW ke GND.  U10 TC4427 dicatu 5 V.\n'
           '• Q1 ISL9V3040: clamp kolektor internal ±400 V; pasang dekat konektor, tab ke heatsink/casing.\n'
           '• Jalur COIL− dan emitor Q1 ke PGND sependek dan selebar mungkin, jauh dari jalur analog.')


# ---------------------------------------------------------------------------
# 6. MCU, TACHO, CAN
# ---------------------------------------------------------------------------
def sheet_mcu():
    d = new()
    left = [('PE0', 'CRANK'), ('PE1', 'CAM'), ('PC0', 'MAP'), ('PC1', 'TPS'), ('PC2', 'CLT'),
            ('PC3', 'IAT'), ('PA4', 'O2'), ('PA5', 'VBAT'), ('PB8', 'CAN_RX'), ('PB9', 'CAN_TX'),
            ('PA11', 'USB_DM'), ('PA12', 'USB_DP')]
    right = [('PD8', 'INJ_A'), ('PD9', 'INJ_B'), ('PD10', 'INJ_3'), ('PD11', 'INJ_4'),
             ('PD12', 'IGN_A'), ('PD13', 'IGN_B'), ('PD14', 'IGN_3'), ('PD15', 'IGN_4'),
             ('PE7', 'PUMP'), ('PE8', 'FAN'), ('PE5', 'IDLE'), ('PE13', 'TACH'), ('PE14', 'CEL')]
    u = ic((0, 0), top_down_left=[(p, p) for p, _ in left], top_down_right=[(p, p) for p, _ in right],
           top=[('5V', 'V5'), ('3V3', 'V3')], bottom=[('GND', 'G')],
           edgepadW=4.5, edgepadH=0.8, pinspacing=1.0, leadlen=0.8)
    d += u
    d += elm.Label().at((u.center[0], u.center[1] + 0.3)).label('Board\nBlack F407VE\n(STM32F407VET6)', fontsize=12)
    for p, net in left:
        d += elm.Line().left().at(getattr(u, p)).length(1.4)
        d += elm.Label().label(net, 'left', fontsize=9.5)
    for p, net in right:
        d += elm.Line().right().at(getattr(u, p)).length(1.4)
        d += elm.Label().label(net, 'right', fontsize=9.5)
    d += elm.Line().up().at(u.V5).length(0.8)
    d += elm.Dot(open=True).label('+5V logika (masuk)', 'left', fontsize=9)
    d += elm.Line().up().at(u.V3).length(1.8)
    d += elm.Dot(open=True).label('+3V3 (keluar)', 'right', fontsize=9)
    d += elm.Line().down().at(u.G).length(0.5)
    gnd(d, d.here)

    x0, y0 = 14, 6.5
    heading(d, x0 - 2, y0 + 4.2, 'Tacho (2 pulsa per putaran)')
    d += elm.Dot(open=True).at((x0, y0)).label('TACH (PE13)', 'left')
    d += elm.Resistor().right().label('R40 100Ω', 'top').length(2.2)
    d += elm.Line().right().length(0.6)
    q = elm.NFet().reverse().anchor('gate')
    d += q
    d += elm.Label().at((q.center[0] + 0.6, q.center[1])).label('Q3 2N7002', fontsize=9.5, halign='left')
    d += elm.Line().down().at(q.source).length(0.4)
    gnd(d, d.here, True)
    d += elm.Line().up().at(q.drain).length(0.6)
    d += (t := elm.Dot())
    d += elm.Line().right().length(2.4)
    d += elm.Dot(open=True).label('TACHO_OUT', 'right')
    d += elm.Resistor().up().at(t.center).label('R41\n2.2k', VL, fontsize=9).length(1.6)
    d += elm.Dot(open=True).label('JP3 → +12V_IGN', 'right', fontsize=9)

    x0, y0 = 14, -3.5
    heading(d, x0 - 1, y0 + 3.4, 'CAN (cadangan)')
    c = ic((x0 + 1.6, y0), top_down_left=[('TXD', 'TXD'), ('RXD', 'RXD')],
           top_down_right=[('CANH', 'H'), ('CANL', 'L')],
           top=[('VCC', 'VCC'), ('VIO', 'VIO')], bottom=[('GND', 'G'), ('S', 'S')],
           edgepadW=4.0, edgepadH=1.4, pinspacing=1.4).anchor('TXD')
    d += c
    d += elm.Label().at((c.center[0], c.center[1])).label('U11\nTJA1051T/3', fontsize=10)
    d += elm.Line().left().at(c.TXD).length(1.2)
    d += elm.Label().label('CAN_TX', 'left', fontsize=9.5)
    d += elm.Line().left().at(c.RXD).length(1.2)
    d += elm.Label().label('CAN_RX', 'left', fontsize=9.5)
    d += elm.Line().up().at(c.VCC).length(0.5)
    rail(d, d.here, '+5V')
    d += elm.Line().up().at(c.VIO).length(0.5)
    rail(d, d.here, '+3V3')
    d += elm.Line().down().at(c.G).length(0.5)
    gnd(d, d.here)
    d += elm.Line().down().at(c.S).length(0.5)
    gnd(d, d.here)
    d += elm.Line().right().at(c.H).length(1.4)
    d += (h := elm.Dot())
    d += elm.Line().right().length(1.4)
    d += elm.Dot(open=True).label('CAN_H', 'right')
    d += elm.Line().right().at(c.L).length(1.4)
    d += (l := elm.Dot())
    d += elm.Line().right().length(1.4)
    d += elm.Dot(open=True).label('CAN_L', 'right')
    d += elm.Resistor().at(h.center).to(l.center).label('R42 120Ω\n(JP4)', VR, fontsize=8.5)

    finish(d, '06_mcu_tacho_can.png', '6. Koneksi board Black F407VE, tacho, CAN',
           'Catatan:\n'
           '• Nama net di kiri/kanan board menyambung ke lembar 2–5 dengan nama yang sama.\n'
           '• USB (PA11/PA12) memakai micro-USB di board. Tuning saat mesin hidup: pakai isolator USB (modul ADuM3160).\n'
           '• TJA1051T/3: VIO = level logika 3.3 V, S ke GND = mode normal. Nomor pin fisik lihat datasheet.\n'
           '• JP3 dipasang bila tachometer butuh ayunan 12 V; JP4 dipasang bila ECU di ujung bus CAN.')


if __name__ == '__main__':
    for f in (sheet_power, sheet_trigger, sheet_analog, sheet_lowside, sheet_ignition, sheet_mcu):
        try:
            f()
            print('OK', f.__name__)
        except Exception as ex:
            import traceback
            traceback.print_exc()
            print('FAIL', f.__name__, ex)
