import csv
import math
import sys
import time

import krpc

CONFIG = {
    # взлёт
    "target_altitude": 90_000,   # высота круговой орбиты, м
    "turn_start": 250,           # высота начала разворота, м
    "turn_end": 45_000,          # высота, на которой ракета ложится на горизонт, м
    "heading": 90,               # курс, град (90 - на восток)
    "max_q": 25_000,             # ограничение скоростного напора, Па (сбрасываем тягу)
    # посадка
    "chute_altitude": 5_000,     # раскрывать парашюты ниже этой высоты над поверхностью, м
    "chute_max_speed": 250,      # ... и только если скорость меньше этой, м/с
    "shield_drop_speed": 150,    # сбросить теплозащитный экран (следующая ступень) при скорости ниже, м/с
    # телеметрия
    "log_file": "telemetry.csv",
    "log_dt": 0.2,               # период записи, с
}


def connect():
    conn = krpc.connect(name="Ева-13 автопилот")
    vessel = conn.space_center.active_vessel
    body_frame = vessel.orbit.body.reference_frame
    flight = vessel.flight(body_frame)          # скорости относительно поверхности Евы/Кербина
    s = {
        "ut": conn.add_stream(getattr, conn.space_center, "ut"),
        "alt": conn.add_stream(getattr, flight, "mean_altitude"),
        "agl": conn.add_stream(getattr, flight, "surface_altitude"),
        "speed": conn.add_stream(getattr, flight, "speed"),
        "vspeed": conn.add_stream(getattr, flight, "vertical_speed"),
        "q": conn.add_stream(getattr, flight, "dynamic_pressure"),
        "rho": conn.add_stream(getattr, flight, "atmosphere_density"),
        "g": conn.add_stream(getattr, flight, "g_force"),
        "apo": conn.add_stream(getattr, vessel.orbit, "apoapsis_altitude"),
        "mass": conn.add_stream(getattr, vessel, "mass"),
    }
    print(f"Подключено: {vessel.name}, тело: {vessel.orbit.body.name}")
    return conn, vessel, s


class Logger:
    FIELDS = ["t", "altitude_m", "altitude_agl_m", "speed_m_s", "vertical_speed_m_s",
              "density_kg_m3", "dynamic_pressure_pa", "g_force", "mass_kg"]

    def __init__(self, s, path):
        self.s, self.t0, self.last = s, s["ut"](), -1e9
        self.f = open(path, "w", newline="", encoding="utf-8")
        self.w = csv.writer(self.f)
        self.w.writerow(self.FIELDS)

    def tick(self):
        now = self.s["ut"]()
        if now - self.last < CONFIG["log_dt"]:
            return
        self.last = now
        s = self.s
        self.w.writerow([round(now - self.t0, 3), s["alt"](), s["agl"](), s["speed"](), s["vspeed"](),
                         s["rho"](), s["q"](), s["g"](), s["mass"]()])

    def close(self):
        self.f.close()


def auto_stage(vessel):
    """Включает следующую ступень, если текущие двигатели выработали топливо."""
    engines = [e for e in vessel.parts.engines if e.active]
    if vessel.control.current_stage > 0 and (not engines or all(not e.has_fuel for e in engines)):
        vessel.control.activate_next_stage()
        print(f"Смена ступени -> {vessel.control.current_stage}")
        time.sleep(0.5)


def launch(conn, vessel, s):
    c = CONFIG
    log = Logger(s, c["log_file"])
    ap = vessel.auto_pilot
    vessel.control.sas = False
    vessel.control.throttle = 1.0
    ap.target_pitch_and_heading(90, c["heading"])
    ap.engage()

    print("Старт через 3 с")
    time.sleep(3)
    vessel.control.activate_next_stage()

    while s["apo"]() < c["target_altitude"]:
        alt = s["alt"]()
        if c["turn_start"] < alt < c["turn_end"]:
            frac = (alt - c["turn_start"]) / (c["turn_end"] - c["turn_start"])
            pitch = 90 * (1 - math.sqrt(frac))          # плавный разворот к горизонту
            ap.target_pitch_and_heading(pitch, c["heading"])
        elif alt >= c["turn_end"]:
            ap.target_pitch_and_heading(0, c["heading"])
        vessel.control.throttle = 0.6 if s["q"]() > c["max_q"] else 1.0
        auto_stage(vessel)
        log.tick()
        time.sleep(0.05)

    vessel.control.throttle = 0.0
    print(f"Апоцентр {s['apo']() / 1000:.1f} км, выходим из атмосферы")
    while s["alt"]() < vessel.orbit.body.atmosphere_depth:
        log.tick()
        time.sleep(0.1)

    circularize(conn, vessel, s)
    log.close()
    print("Орбита: перицентр %.1f км, апоцентр %.1f км"
          % (vessel.orbit.periapsis_altitude / 1000, vessel.orbit.apoapsis_altitude / 1000))


def circularize(conn, vessel, s):
    """Манёвр в апоцентре до круговой орбиты (формула vis-viva)."""
    mu = vessel.orbit.body.gravitational_parameter
    r = vessel.orbit.apoapsis
    a1 = vessel.orbit.semi_major_axis
    v1 = math.sqrt(mu * (2 / r - 1 / a1))     # vis-viva: скорость в апоцентре
    v2 = math.sqrt(mu / r)                    # круговая скорость
    dv = v2 - v1
    node = vessel.control.add_node(s["ut"]() + vessel.orbit.time_to_apoapsis, prograde=dv)
    execute_node(conn, vessel, s, node)


def burn_time(vessel, dv):
    """Время работы двигателя для приращения dv (формула Циолковского)."""
    F = vessel.available_thrust
    isp = vessel.specific_impulse * 9.82
    m0 = vessel.mass
    m1 = m0 / math.exp(dv / isp)
    return (m0 - m1) / (F / isp)


def execute_node(conn, vessel, s, node):
    ap = vessel.auto_pilot
    dv = node.delta_v
    t_burn = burn_time(vessel, dv)
    print(f"Манёвр: dv = {dv:.1f} м/с, работа двигателя {t_burn:.1f} с")

    ap.reference_frame = node.reference_frame
    ap.target_direction = (0, 1, 0)
    ap.wait()
    conn.space_center.warp_to(node.ut - t_burn / 2 - 10)
    while s["ut"]() < node.ut - t_burn / 2:
        time.sleep(0.05)

    vessel.control.throttle = 1.0
    while node.remaining_delta_v > 10:
        auto_stage(vessel)
        time.sleep(0.02)
    vessel.control.throttle = 0.1             # дожигаем малой тягой
    last = node.remaining_delta_v
    while node.remaining_delta_v > 0.3 and node.remaining_delta_v <= last + 0.05:
        last = node.remaining_delta_v
        time.sleep(0.02)
    vessel.control.throttle = 0.0
    node.remove()


def land(conn, vessel, s):
    c = CONFIG
    sc = conn.space_center
    log = Logger(s, c["log_file"])
    vessel.control.throttle = 0.0
    vessel.control.sas = True
    time.sleep(0.2)
    vessel.control.sas_mode = sc.SASMode.retrograde   # теплозащитным экраном вперёд
    print("Ждём вход в атмосферу...")

    shield_dropped = False
    chutes_open = False
    while vessel.situation not in (sc.VesselSituation.landed, sc.VesselSituation.splashed):
        agl, speed = s["agl"](), s["speed"]()
        if not chutes_open and agl < c["chute_altitude"] and speed < c["chute_max_speed"]:
            for p in vessel.parts.parachutes:
                p.deploy()
            chutes_open = True
            print(f"Парашюты раскрыты: высота {agl:.0f} м, скорость {speed:.1f} м/с")
        if chutes_open and not shield_dropped and speed < c["shield_drop_speed"]:
            vessel.control.activate_next_stage()      # сброс теплозащитного экрана
            shield_dropped = True
            print("Теплозащитный экран сброшен")
        log.tick()
        time.sleep(0.05)

    log.tick()
    log.close()
    print(f"Посадка! Вертикальная скорость касания {s['vspeed']():.2f} м/с")


def log_only(conn, vessel, s):
    log = Logger(s, CONFIG["log_file"])
    print(f"Пишем телеметрию в {CONFIG['log_file']}, остановка - Ctrl+C")
    try:
        while True:
            log.tick()
            time.sleep(0.05)
    except KeyboardInterrupt:
        log.close()
        print("Запись остановлена")


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "log"
    conn, vessel, s = connect()
    {"launch": launch, "land": land, "log": log_only}[mode](conn, vessel, s)
