import argparse
import curses
import math
import struct
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import can


CAN_ID = {
    "velocity": 0x1A0,
    "angle": 0x2A0,
    "torque": 0x3A0,
    "current": 0x4A0,
    "save": 0x5A0,
    "pid": 0x6A0,
    "calibration": 0x7A0,
}
CALIBRATION = {
    0: "не запускалась",
    1: "успешна",
    2: "ошибка параметров",
    3: "ошибка ШИМ",
    4: "ошибка или таймаут АЦП",
    5: "превышен фазный ток",
    6: "ошибка или таймаут энкодера",
    7: "поворот вне допуска",
    8: "вал не вернулся в исходное положение",
}
LOOP = {"id": 0, "iq": 1, "velocity": 2, "position": 3}
GAIN = {"kp": 1, "ki": 2, "kd": 4}
TARGET_LABEL = {"angle": "Угол, рад", "velocity": "Скорость, рад/с",
                "current": "Ток Iq, А", "torque": "Момент, Н·м"}
MODES = {CAN_ID[cmd] >> 8: cmd for cmd in TARGET_LABEL}
# Match the GM6208-150T settings in embed/src/main.c.
IQ_LIMIT = 1.02
KT = 0.25
LIMIT = {"angle": math.tau, "velocity": 5.0, "current": IQ_LIMIT, "torque": IQ_LIMIT * KT}


def open_bus():
    return can.Bus(
        interface="socketcan",
        channel="can0",
        receive_own_messages=False,
        can_filters=[{"can_id": 0x0A0, "can_mask": 0x7FF, "extended": False}],
    )


def receive_reply(bus, stage, timeout=0.02):
    frame = bus.recv(timeout=timeout)
    if frame is None:
        raise TimeoutError(f"Нет ответа 0x0A0: {stage}")
    if (
        frame.arbitration_id != 0x0A0
        or frame.is_extended_id
        or frame.is_remote_frame
        or frame.is_error_frame
        or len(frame.data) != 8
    ):
        raise ValueError(f"Некорректный ответ ({stage}): {frame}")
    return frame.data


def send(bus, command, data):
    message = can.Message(
        arbitration_id=CAN_ID[command], is_extended_id=False, data=data
    )
    bus.send(message, timeout=0.1)


def read_value(bus, command):
    send(bus, command, b"\x00")
    data = receive_reply(bus, command)
    if command == "calibration":
        return struct.unpack("<BBHf", data)
    if command == "current":
        return struct.unpack("<3f", data + receive_reply(bus, "ток C")[:4])
    return struct.unpack_from("<f", data)[0]


def gains_for(loop):
    return ("kp", "ki") if loop in ("velocity", "position") else ("kp", "ki", "kd")


def read_settings(bus, index):
    send(bus, "pid", bytes([index]))
    data = receive_reply(bus, "настройки")
    if data[:2] != bytes([CAN_ID["pid"] >> 8, index]):
        raise ValueError("Неверный ответ на запрос настроек")
    for _ in range(2 if index == 0xFF else 1):
        data += receive_reply(bus, "настройки")
    return data


def read_pid(bus, loop):
    data = read_settings(bus, LOOP[loop])
    values = struct.unpack_from("<3f", data, 4)
    if data[2:4] != bytes(2) or not all(math.isfinite(x) and x >= 0 for x in values):
        raise ValueError("Некорректные коэффициенты PID")
    return dict(zip(gains_for(loop), values))


def save_pid(bus, loop=None):
    data = b"\x01" if loop is None else bytes([1, LOOP[loop]])
    send(bus, "save", data)
    # FlashDB may erase a page before writing the new record.
    reply = receive_reply(bus, "сохранение PID", timeout=0.5)
    if reply[0] != CAN_ID["save"] >> 8 or reply[2:] != bytes(6):
        raise ValueError("Неверный ответ на сохранение PID")
    if reply[1] == 1:
        raise ValueError("Запись отклонена, ШИМ включён")
    if reply[1] == 2:
        raise ValueError("Ошибка выбора PID или записи во Flash")
    if reply[1] != 0:
        raise ValueError(f"Неизвестный статус сохранения {reply[1]}")
    return f"Во Flash сохранён PID {loop or 'активного режима'}"


def save_changes(bus, baseline, selected=None):
    loops = [selected] if selected else LOOP
    if any(loop not in baseline for loop in loops):
        return {}, "Дождитесь первого чтения PID"

    saved = {}
    for loop in loops:
        try:
            # Enter has no acknowledgement. Check what the drive actually applied.
            values = read_pid(bus, loop)
            if values == baseline[loop]:
                continue
            save_pid(bus, loop)
            saved[loop] = values
        except (can.CanError, OSError, ValueError) as error:
            return saved, f"{loop} — {error}. Сохранено {len(saved)}"
    status = "Сохранено — " + ", ".join(saved) if saved else "Нет изменений PID"
    return saved, status


def read_targets(bus):
    data = read_settings(bus, 0xFF)
    mode = MODES.get(data[2])
    target, speed, id_ref, iq_ref, kt = struct.unpack_from("<5f", data, 4)
    if not mode or data[3] > 1 or not all(map(math.isfinite, (target, speed, id_ref, iq_ref, kt))):
        raise ValueError("Некорректные уставки")
    if mode == "torque":
        if kt <= 0:
            raise ValueError("Некорректный Kt")
        target *= kt
    values = {mode: f"Задано {target:.6g}"}
    if not data[3]:
        return "FOC выключен. Последняя уставка", values
    if mode == "angle":
        values["velocity"] = f"От PI угла {speed:.5g}"
    if mode in ("angle", "velocity"):
        values["current"] = f"От PI скорости {iq_ref:.5g}"
    elif mode == "torque":
        values["current"] = f"Из момента {iq_ref:.5g}"
    name = TARGET_LABEL[mode].split(",")[0]
    return f"Режим {name}   Цели Id {id_ref:.5g} А  Iq {iq_ref:.5g} А", values


def read_telemetry():
    with open_bus() as bus:
        counter = 0
        while True:
            angle = read_value(bus, "angle")
            if counter % 10 == 0:
                ia, ib, ic = read_value(bus, "current")
            counter += 1
            yield angle, ia, ib, ic


def encode(command, value, loop=None, gain=None):
    if not math.isfinite(value):
        raise ValueError("Нужно конечное число")
    if command in LIMIT and abs(value) > LIMIT[command]:
        if command == "torque":
            raise ValueError(f"Не отправлено. Предел момента ±{LIMIT[command]:g} Н·м")
        raise ValueError(f"Предел для {command} ±{LIMIT[command]:g}")
    if command == "pid":
        if value < 0:
            raise ValueError("Коэффициент не может быть отрицательным")
        if gain not in gains_for(loop):
            raise ValueError("Для скорости и положения доступны только kp и ki")
        return struct.pack("<BBf", LOOP[loop], GAIN[gain], value)
    return struct.pack("<f", value)


def read_dashboard(bus, loop):
    angle = read_value(bus, "angle")
    ia, ib, ic = read_value(bus, "current")
    try:
        speed = f"{read_value(bus, 'velocity'):.3f}"
        warning = ""
    except TimeoutError:
        # Diagnostic firmware only reports angle and currents.
        speed = "—"
        warning = "Нет скорости. Изменение уставок и PID отключено."
    try:
        summary, targets = read_targets(bus)
        gains = read_pid(bus, loop)
    except TimeoutError:
        summary, targets, gains = "Нет ответа по уставкам и PID. Проверьте прошивку.", {}, {}
    return (
        f"can0   Угол {angle:.3f} рад    Скорость {speed} рад/с",
        f"Ia {ia:.3f} А    Ib {ib:.3f} А    Ic {ic:.3f} А",
        summary,
    ), warning, targets, gains


def interactive(screen, bus):
    # All replies share ID 0x0A0, so keep CAN transactions sequential.
    with ThreadPoolExecutor(max_workers=1) as worker:
        run_ui(screen, bus, worker)


def run_ui(screen, bus, worker):
    rows = [(cmd, None, name) for cmd, name in TARGET_LABEL.items()] + [
        ("pid", "id", "Ток Id"),
        ("pid", "iq", "Ток Iq"),
        ("pid", "velocity", "Скорость"),
        ("pid", "position", "Положение"),
    ]
    row = column = 0
    text = status = ""
    telemetry = ("Ожидание данных can0", "")
    targets, coefficients, baseline = {}, {}, {}
    loops = list(LOOP)
    poll_index = 0
    next_read = 0
    save_deadline = 0
    offline = "Ожидание связи"
    poll = sending = pending = None
    screen.timeout(10)
    while True:
        command, loop, _ = rows[row]
        gains = gains_for(loop)
        gain = gains[column] if loop else None
        if poll is not None and poll.done():
            try:
                telemetry, offline, targets, values = poll.result()
                if values:
                    coefficients[loops[poll_index]] = values
                    baseline.setdefault(loops[poll_index], values)
                    poll_index = (poll_index + 1) % len(loops)
                else:
                    coefficients.clear()
            except (can.CanError, TimeoutError, ValueError, OSError) as error:
                offline = f"Данные устарели. {error}"
                targets, coefficients = {}, {}
                telemetry = ("Ожидание данных can0",)
            poll = None
            if offline and pending and pending[0] is send:
                pending = None
                status = "Команда отменена из-за потери связи"

        if sending is not None and sending.done():
            try:
                result = sending.result()
                if result is None:
                    status = f"Отправлено {sent_name} (без подтверждения)"
                else:
                    saved, status = result
                    baseline.update(saved)
                    coefficients.update(saved)
            except (can.CanError, OSError, ValueError) as error:
                status = str(error)
            sending = pending = None

        if poll is None and sending is None:
            if pending:
                sending = worker.submit(*pending)
            elif time.monotonic() >= next_read:
                poll = worker.submit(read_dashboard, bus, loops[poll_index])
                next_read = time.monotonic() + 0.05

        screen.erase()
        height, width = screen.getmaxyx()
        if height < 16 or width < 58:
            screen.addnstr(0, 0, "Увеличьте окно до 58×16", max(0, width - 1))
        else:
            for i, line in enumerate(telemetry):
                screen.addnstr(i, 0, line, width - 1, curses.A_BOLD)
            screen.addstr(3, 0, "↑↓ выбор   ←→ Kp/Ki/Kd   Enter отправить   q выход")
            screen.addnstr(4, 0, offline, width - 1)
            for i, (cmd, pid, name) in enumerate(rows):
                if cmd == "torque":
                    name += f" (±{LIMIT[cmd]:g})"
                title = f"{name:<24} {targets.get(cmd, '—')}"
                if pid:
                    values = coefficients.get(pid, {})
                    title = f"PID {name:<10}"
                    for key in gains_for(pid):
                        value = f"{values[key]:.6g}" if key in values else "—"
                        item = f"{key.title()}={value}"
                        if key in values and values[key] != baseline[pid][key]:
                            item += "*"
                        title += f" [{item}]" if i == row and key == gain else f" {item}"
                screen.addnstr(
                    5 + i,
                    0,
                    ("> " if i == row else "  ") + title,
                    width - 1,
                    curses.A_REVERSE if i == row else curses.A_NORMAL,
                )
            screen.addnstr(13, 0, "S — выбранный PID   SA — все изменённые   * — изменено", width - 1)
            screen.addnstr(15, 0, status, width - 1)
            line = f"Значение > {text}"
            if not text and loop in coefficients:
                old, new = baseline[loop][gain], coefficients[loop][gain]
                if old != new:
                    line = f"{gain.title()}  {old:.7g} → {new:.7g}   Δ {new-old:+.6g}"
            screen.addnstr(14, 0, line, width - 1)
        key = screen.getch()
        if key in (ord("q"), ord("Q")):
            return
        if height < 16 or width < 58:
            save_deadline = 0
            continue
        if save_deadline:
            if key == -1 and time.monotonic() < save_deadline:
                continue
            save_deadline = 0
            status = ""
            save_all = key in (ord("a"), ord("A"))
            if save_all or key == -1:
                if not save_all and not loop:
                    status = "Выберите строку PID"
                    continue
                pending = (save_changes, bus, baseline, None if save_all else loop)
                status = "Проверка изменений PID…"
                continue
        if key in (curses.KEY_UP, curses.KEY_DOWN):
            row = (row + (1 if key == curses.KEY_DOWN else -1)) % len(rows)
            column, text = 0, ""
        elif loop and key in (curses.KEY_LEFT, curses.KEY_RIGHT):
            column = (column + (1 if key == curses.KEY_RIGHT else -1)) % len(gains)
            text = ""
        elif key in (curses.KEY_BACKSPACE, 8, 127):
            text = text[:-1]
        elif key == 27:
            text = ""
        elif key in (ord("s"), ord("S")) and not pending:
            if text:
                status = "Сначала отправьте значение или очистите ввод клавишей Esc"
                continue
            save_deadline = time.monotonic() + 0.5
            status = "A — сохранить все изменения, Esc — отменить"
        elif key in (10, 13, curses.KEY_ENTER) and text and not offline and not pending:
            if loop and loop not in baseline:
                status = "Дождитесь первого чтения PID"
                continue
            try:
                value = float(text.replace(",", "."))
            except ValueError:
                status = "Введите число, например 0.05"
                continue
            try:
                data = encode(command, value, loop, gain)
                name = f"pid {loop} {gain}" if loop else command
                sent_name = f"{name} {value:g}"
                pending = (send, bus, command, data)
                status = f"Отправка {sent_name}…"
                text = ""
            except (ValueError, OverflowError) as error:
                status = str(error)
        elif 0 <= key < 128 and chr(key) in "0123456789-+.eE," and len(text) < 24:
            text += chr(key)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Без аргументов — управление с клавиатуры и телеметрия can0.",
        epilog="Примеры — targets | pid | pid iq | pid iq kp | pid iq kp 3 | save iq",
    )
    commands = parser.add_subparsers(dest="command")
    for name, unit in (("angle", "рад"), ("velocity", "рад/с"), ("current", "А")):
        help_text = (
            "Читать Ia, Ib, Ic или задать Iq, А"
            if name == "current"
            else f"Чтение или запись, {unit}"
        )
        cmd = commands.add_parser(name, help=help_text)
        cmd.add_argument(
            "value",
            type=float,
            nargs="?",
            help=f"Уставка в {unit}, без значения — чтение",
        )

    commands.add_parser("calibration", help="Прочитать результат калибровки").set_defaults(value=None)
    torque = commands.add_parser("torque", help=f"Момент до ±{LIMIT['torque']:g} Н·м")
    torque.add_argument("value", type=float)
    commands.add_parser("targets", help="Прочитать действующие уставки").set_defaults(value=None)
    save = commands.add_parser("save", help="Сохранить PID во Flash при отключённом ШИМ")
    save.add_argument("loop", nargs="?", choices=LOOP, help="Без аргумента — PID активного режима")
    save.set_defaults(value=None)
    pid = commands.add_parser("pid", help="Читать коэффициенты или изменить один")
    pid.add_argument("loop", nargs="?", choices=LOOP)
    pid.add_argument("gain", nargs="?", choices=GAIN)
    pid.add_argument("value", nargs="?", type=float)

    parser.set_defaults(loop=None, gain=None)
    args = parser.parse_args()
    if args.command == "pid" and args.gain and args.gain not in gains_for(args.loop):
        parser.error("Для скорости и положения доступны только kp и ki")
    if args.command and args.value is not None:
        try:
            args.data = encode(args.command, args.value, args.loop, args.gain)
        except (ValueError, OverflowError) as error:
            parser.error(str(error))
    return args


def main():
    args = parse_args()
    if args.command is None:
        if sys.stdin.isatty() and sys.stdout.isatty():
            with open_bus() as bus:
                curses.wrapper(interactive, bus)
            return
        for angle, ia, ib, ic in read_telemetry():
            print(
                f"\rAngle: {angle:.3f} rad | "
                f"Ia: {ia:.3f} A, Ib: {ib:.3f} A, Ic: {ic:.3f} A",
                end="\x1b[K",
                flush=True,
            )
            time.sleep(0.05)
        return

    with open_bus() as bus:
        if args.command == "save":
            print(save_pid(bus, args.loop))
        elif args.command == "targets":
            summary, targets = read_targets(bus)
            print(summary)
            for cmd, name in TARGET_LABEL.items():
                print(f"{name:<18} {targets.get(cmd, '—')}")
        elif args.command == "pid" and args.value is None:
            for loop in ([args.loop] if args.loop else LOOP):
                values = read_pid(bus, loop)
                if args.gain:
                    print(f"{values[args.gain]:.7g}")
                else:
                    print(f"{loop:<10}", "  ".join(f"{k.title()}={v:.7g}" for k, v in values.items()))
        elif args.value is None:
            value = read_value(bus, args.command)
            if args.command == "calibration":
                code, running, peak_ma, delta = value
                result = CALIBRATION.get(code, f"неизвестный код {code}")
                travel = f"{math.degrees(delta):+.2f}°" if math.isfinite(delta) else "нет данных"
                print(f"Калибровка — {result}. Поворот {travel}, пик {peak_ma} мА, motor.running={running}")
            elif args.command == "current":
                ia, ib, ic = value
                print(f"Ia: {ia:.3f} A, Ib: {ib:.3f} A, Ic: {ic:.3f} A")
            else:
                print(f"{value:.6f}", "rad" if args.command == "angle" else "rad/s")
        else:
            send(bus, args.command, args.data)
            print(
                f"Отправлено {CAN_ID[args.command]:03X}#{args.data.hex().upper()} (без подтверждения)"
            )


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print()
    except (can.CanError, ValueError, OverflowError, OSError, curses.error) as error:
        raise SystemExit(f"Ошибка CAN-теста: {error}")
