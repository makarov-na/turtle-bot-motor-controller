#!/usr/bin/env python3
"""Консольный пульт управления ботом по Bluetooth (HC-06).

Запуск:
    python3 controller.py /dev/rfcomm0

Перед запуском убедись, что RFCOMM-канал жив:
    - бот включён, HC-06 спарен с ПК (PIN 1234);
    - канал привязан: sudo rfcomm bind 0 00:21:13:00:0C:E3 1

Кнопки:
    Up    — линейная скорость +10%
    Down  — линейная скорость -10% (ниже 0 — задний ход)
    Left  — угловая скорость +10%
    Right — угловая скорость -10%
    Space — пауза: плавный спуск к нулю, затем PID-удержание; ещё раз — плавный разгон
    q     — выход (перед выходом боту уходит set_speed 0.0 0.0)

Интерфейс — полноэкранная панель (alternate screen buffer): статус с
абсолютными значениями команды, живая таблица последних 50 ack-ответов
бота (свежие сверху, последний подсвечен инверсией) и футер-подсказки.
На выходе экран восстанавливается.

Текущая команда повторяется каждые 200 мс (heartbeat, питает watchdog
прошивки). Плавные пауза и resume идут ступенями не более 10% от максимума
на этом же heartbeat: отдельных таймеров и более частой отправки нет.
Используется только стандартная библиотека Python.

Подключение считается установленным только после первого ack от бота:
успешные open и write ничего не доказывают — на закрытом канале они проходят,
а канал отваливается через несколько секунд. RFCOMM поднимается лениво
(замерено 5-20 с), поэтому пульт ждёт до 30 с и повторяет попытки сам. Первые
десяток секунд после запуска на панели висит «Подключение ...» — это норма,
перезапускать пульт не надо. Выход по q работает и во время ожидания.
"""

import argparse
import errno
import fcntl
import os
import re
import select
import shutil
import struct
import sys
import termios
import time
import tty
from collections import deque
from dataclasses import dataclass

HEARTBEAT_MS = 200
STEP_PCT = 10.0
# Шаг плавной паузы/resume: не более 10% от максимума за heartbeat. Отдельная
# константа, чтобы тюнинг рампы не менял шаг стрелок.
RAMP_STEP_PCT = 10.0
CLAMP_MIN = -100.0
CLAMP_MAX = 100.0
# Скорость виртуального tty /dev/rfcomm0. Реальную скорость UART задаёт
# HC-06 (AT+BAUD8); здесь она должна совпадать, иначе настройка вводит в
# заблуждение. Должна совпадать с kSerialBaud в
# src/app_config.h.
PORT_BAUD = termios.B115200
# Открытие rfcomm-узла и запись в него ничего не говорят о наличии связи: на
# закрытом канале os.open и os.write оба проходят успешно, а данные никуда не
# уходят. Поэтому связь подтверждает только первый разобранный ack от бота.
#
# Канал при этом поднимается лениво: на этой связке замерено 5-20 с, пока бот
# и адаптер договариваются. Прежние 5 попыток по 0.5 с (2.5 с) этот подъём не
# покрывали, поэтому пульт «работал со 2-3 запуска». Окно покрывает замер с
# запасом; решение принимается по времени, а не по числу попыток.
# Сколько ждать первый ack в пределах одной попытки открытия. Канал может
# подниматься лениво, поэтому попытка не одна: connect() повторяет открытие
# с паузой, пока не истечёт общее окно CONNECT_WINDOW_S.
LINK_TIMEOUT_S = 5.0
CONNECT_WINDOW_S = 30.0
RECONNECT_DELAY_S = 0.5
# Пустое чтение после готовности select() для VMIN=0 штатно, но серия таких
# чтений означает, что канал закрыт и данных больше не будет: на живом канале
# ack приходят каждые 200 мс.
MAX_EMPTY_READS = 3
# Пауза после пустого чтения. Без неё цикл крутится на EOF со скоростью
# процессора: в замере на закрытом канале — 710 411 чтений за 8 с.
EMPTY_READ_PAUSE_S = 0.05
# Сколько ждать, пока уйдёт финальный stop при выходе. На живом канале
# очередь пустеет за единицы миллисекунд, на мёртвом не пустеет вовсе —
# поэтому ожидание короткое, а остаток отбрасывается (см. close_port).
EXIT_DRAIN_S = 0.2

V_MAX_MM_S = 300.0
WHEELBASE_MM = 185.0
# Лимиты должны совпадать с константами kVMaxMmS и kWheelbaseMm в
# src/app_config.h
OMEGA_MAX_RAD_S = 2.0 * V_MAX_MM_S / WHEELBASE_MM

KEY_UP = (b"\x1b[A", b"\x1bOA")
KEY_DOWN = (b"\x1b[B", b"\x1bOB")
KEY_RIGHT = (b"\x1b[C", b"\x1bOC")
KEY_LEFT = (b"\x1b[D", b"\x1bOD")

SPACE = b" "

# Выход шлёт нулевую уставку; прошивка удерживает её через PID в состоянии
# Run, а не выполняет power_stop(). Пауза приводит к этой же уставке плавной
# рампой (см. RAMP_STEP_PCT).
STOP_COMMAND = "set_speed 0.0 0.0\n"

TELEMETRY_LINES = 50

# Анти-грязь: если вдруг пойдёт мусор без перевода строки, буфер не растёт.
MAX_RX_BUFFER = 512

serial_fd = None


def write_all(fd, data, timeout=1.0):
    # Дескриптор неблокирующий, поэтому на переполненном буфере запись может
    # не пройти сразу. Ждём готовности, но ограниченно: бесконечное ожидание
    # подвесило бы панель и обработку клавиш.
    deadline = time.monotonic() + timeout
    while data:
        try:
            n = os.write(fd, data)
        except BlockingIOError:
            n = None
        except OSError as exc:
            if exc.errno not in (errno.EAGAIN, errno.EWOULDBLOCK):
                raise
            n = None
        if n is None:
            if time.monotonic() >= deadline:
                raise OSError(errno.EAGAIN, "запись не прошла за {:g} с".format(timeout))
            select.select([], [fd], [], 0.2)
            continue
        data = data[n:]


def format_command(linear_pct, angular_pct):
    linear_mm_s = linear_pct / 100.0 * V_MAX_MM_S
    omega_rad_s = angular_pct / 100.0 * OMEGA_MAX_RAD_S
    return "set_speed {:.1f} {:.2f}\n".format(linear_mm_s, omega_rad_s)


def send_command(fd, linear_pct, angular_pct):
    try:
        write_all(fd, format_command(linear_pct, angular_pct).encode())
    except OSError as exc:
        raise LinkLost() from exc


def outgoing_speed(state):
    # Последняя реально отправленная уставка — её же использует probe при
    # подключении/реконнекте. Пауза/resume двигают её ступенями.
    return state["ramp_linear"], state["ramp_angular"]


def ramp_step(linear, angular, target_linear, target_angular, max_step):
    # Ограничитель шага в процентах: общий коэффициент масштабирует обе
    # разности, не поворачивая вектор изменения; модуль каждой компоненты
    # меняется не больше max_step.
    d_linear = target_linear - linear
    d_angular = target_angular - angular
    largest = max(abs(d_linear), abs(d_angular))
    if largest <= max_step:
        return target_linear, target_angular
    k = max_step / largest
    return linear + d_linear * k, angular + d_angular * k


def advance_ramp(state):
    # Цель рампы: сохранённая команда в движении, ноль на паузе.
    if state.get("paused"):
        target_linear, target_angular = 0.0, 0.0
    else:
        target_linear, target_angular = state["linear"], state["angular"]
    state["ramp_linear"], state["ramp_angular"] = ramp_step(
        state["ramp_linear"], state["ramp_angular"],
        target_linear, target_angular, RAMP_STEP_PCT)
    return state["ramp_linear"], state["ramp_angular"]


class LinkLost(Exception):
    pass


class UserQuit(Exception):
    """Пользователь нажал выход во время ожидания связи."""
    pass


def status_line(linear_pct, angular_pct):
    linear_mm_s = linear_pct / 100.0 * V_MAX_MM_S
    omega_rad_s = angular_pct / 100.0 * OMEGA_MAX_RAD_S
    return ("lin {:+.0f}% ({:+.0f} мм/с)  ang {:+.0f}% ({:+.2f} рад/с)"
            .format(linear_pct, linear_mm_s, angular_pct, omega_rad_s))


# ---------------------------------------------------------------------------
# Телеметрия: парсинг ack и кольцевой буфер последних значений.
# Формат строки с бота (src/telemetry/telemetry.cpp):
#   ack <n> <v> <w> mL=<ml> mR=<mr> oL=<ol> oR=<or> iL=<il> iR=<ir>
# v/w — уставка (линейная мм/с, угловая рад/с), mL/mR — изм. мм/с,
# oL/oR — ШИМ ±255, iL/iR — интеграл ПИД (±PID_INTEGRAL_LIMIT).
# Невалидные строки возвращают None.
# ---------------------------------------------------------------------------
_ACK_RE = re.compile(
    r"^ack\s+(\d+)\s+([-+]?\d*\.?\d+)\s+([-+]?\d*\.?\d+)"
    r"\s+mL=([-+]?\d*\.?\d+) mR=([-+]?\d*\.?\d+)"
    r"\s+oL=([-+]?\d*\.?\d+) oR=([-+]?\d*\.?\d+)"
    r"\s+iL=([-+]?\d*\.?\d+) iR=([-+]?\d*\.?\d+)\s*$"
)


@dataclass
class Ack:
    n: int
    v: float
    w: float
    mL: float
    mR: float
    oL: float
    oR: float
    iL: float
    iR: float


def parse_ack(line):
    m = _ACK_RE.match(line)
    if not m:
        return None
    n, v, w, mL, mR, oL, oR, iL, iR = m.groups()
    return Ack(int(n), float(v), float(w), float(mL), float(mR),
               float(oL), float(oR), float(iL), float(iR))


class TelemetryRing:
    def __init__(self, maxlen=TELEMETRY_LINES):
        self._items = deque(maxlen=maxlen)

    def push(self, ack):
        self._items.appendleft(ack)

    def clear(self):
        self._items.clear()

    def items(self):
        return list(self._items)


# ---------------------------------------------------------------------------
# Рендер панели (ANSI, alternate screen buffer). Чистые функции: без ввода-
# вывода, тестируются без TTY.
# ---------------------------------------------------------------------------
_ESC = "\x1b"
# Три пробела слева — не опечатка. Правый край каждой метки обязан совпадать с
# правым краем своей колонки в format_row (`{:>4d}` + восемь `{:>6.xf}`),
# а строка данных выходит на 60 символов. Лишний пробел слева ставит все девять
# меток вровень с границами колонок.
_TABLE_HEADER = "   #      v      w     mL     mR     oL     oR     iL     iR"

# Расшифровка колонок. Короткие имена в заголовке оставлены как имена полей
# протокола ack — длинные не помещаются в ширину колонки (6 символов) и
# разъехались бы со строкой данных. Ширина строк — 43 и 55 символов, то есть
# не шире самой таблицы (60).
_TABLE_LEGEND = (
    "v,w — уставка: линейная мм/с, угловая рад/с",
    "mL,mR — изм. мм/с · oL,oR — ШИМ ±255 · iL,iR — интеграл",
)


def screen_on():
    sys.stdout.write("{}[?1049h{}[?25l".format(_ESC, _ESC))
    sys.stdout.flush()


def screen_off():
    sys.stdout.write("{}[?25h{}[?1049l".format(_ESC, _ESC))
    sys.stdout.flush()


def terminal_cols():
    try:
        cols = shutil.get_terminal_size(fallback=(80, 24)).columns
    except Exception:
        cols = 0
    return cols if cols > 0 else 80


def crop(line, cols):
    if cols < 0:
        cols = 0
    line = line[:cols]
    return line + " " * (cols - len(line))


def invert_line(line):
    return "{esc}[7m{line}{esc}[0m".format(esc=_ESC, line=line)


def format_row(ack):
    return "{:>4d} {:>6.1f} {:>6.2f} {:>6.1f} {:>6.1f} {:>6.1f} {:>6.1f} {:>6.1f} {:>6.1f}".format(
        ack.n, ack.v, ack.w, ack.mL, ack.mR, ack.oL, ack.oR, ack.iL, ack.iR)


def render_panel(status, rows, footer, cols=80):
    """Статус + расшифровка колонок + заголовок + таблица (свежие сверху) + футер.

    Расшифровка печатается над заголовком, отделённая от него пустой строкой,
    и не занимает строки таблицы: высота панели от неё не зависит.

    Возвращает строку с ESC[H у начала; финал ESC[J затирает остатки
    предыдущей отрисовки. rows — итерация ack, индекс 0 = самый свежий.
    """
    lines = [crop(status, cols), ""]
    for legend_line in _TABLE_LEGEND:
        lines.append(crop(legend_line, cols))
    lines.append("")
    lines.append(_TABLE_HEADER)
    data_rows = 0
    first = True
    for ack in rows:
        row = crop(format_row(ack), cols)
        if first:
            row = invert_line(row)
            first = False
        lines.append(row)
        data_rows += 1
    if data_rows == 0:
        lines.append(crop("(нет ack — ждём телеметрию)", cols))
        data_rows = 1
    for _ in range(max(0, TELEMETRY_LINES - data_rows)):
        lines.append(crop("", cols))
    lines.append("")
    for f in footer.split("\n"):
        lines.append(crop(f, cols))
    body = "\r\n".join(lines)
    return "{}[H".format(_ESC) + body + "{}[J".format(_ESC)


def outq_bytes(fd):
    """Сколько байт ещё не отправлено. None, если ioctl недоступен."""
    try:
        buf = fcntl.ioctl(fd, termios.TIOCOUTQ, struct.pack("i", 0))
        return struct.unpack("i", buf)[0]
    except (OSError, AttributeError, termios.error):
        return None


def close_port(fd):
    """Закрывает порт, не давая close() зависнуть на мёртвом канале.

    На закрытом RFCOMM close() блокируется на 30 с (таймаут протокола), если
    в исходящем буфере остались непереданные байты. Сброс очереди отправки
    снимает это: вход не затрагивается, а недоставленные данные всё равно
    потеряны — канал мёртв. Проверено замером: close 30.3 с -> 0.00 с.
    """
    try:
        termios.tcflush(fd, termios.TCOFLUSH)
    except (OSError, termios.error):
        pass
    try:
        os.close(fd)
    except OSError:
        pass


def shutdown():
    global serial_fd
    if serial_fd is not None:
        try:
            # Даём короткий шанс дослать stop на живом канале. На мёртвом
            # очередь так и стоит, поэтому ожидание ограничено: иначе выход
            # залипнет на протокольном таймауте.
            write_all(serial_fd, STOP_COMMAND.encode(), timeout=0.2)
            deadline = time.monotonic() + EXIT_DRAIN_S
            while time.monotonic() < deadline:
                queued = outq_bytes(serial_fd)
                if not queued:
                    break
                time.sleep(0.01)
        except OSError:
            pass
        close_port(serial_fd)
        serial_fd = None


def configure_port(fd):
    # Скорость и режим линии. Дескриптор остаётся неблокирующим: готовность
    # приходит через select(), а write_all и read_ack_lines сами обрабатывают
    # EAGAIN. Блокирующий режим здесь не нужен и мешал бы закрытию порта.
    attrs = termios.tcgetattr(fd)
    attrs[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK
                  | termios.ISTRIP | termios.INLCR | termios.IGNCR
                  | termios.ICRNL | termios.IXON)
    attrs[1] = 0
    attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
    attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
    attrs[3] = 0
    attrs[4] = PORT_BAUD
    attrs[5] = PORT_BAUD
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def read_ack_lines(fd, rx):
    """Читает всё готовое и возвращает (список ack, неполный хвост, пустых чтений).

    Пустое чтение — не ошибка сама по себе (VMIN=0 вправе так ответить), но
    серию из них обрабатывает вызывающий код.
    """
    acks = []
    empty = 0
    while True:
        try:
            data = os.read(fd, 4096)
        except BlockingIOError:
            break
        if not data:
            empty += 1
            break
        if len(rx) + len(data) > MAX_RX_BUFFER:
            rx = rx[-(MAX_RX_BUFFER // 4):]
        rx += data
        while b"\n" in rx:
            line, rx = rx.split(b"\n", 1)
            ack = parse_ack(line.decode(errors="replace").strip())
            if ack is not None:
                acks.append(ack)
    return acks, rx, empty


def wait_first_ack(fd, probe, timeout, on_tick=None):
    """Шлёт probe на heartbeat и ждёт первый разобранный ack от бота.

    Успешные os.open/os.write ничего не доказывают: на закрытом RFCOMM-канале
    оба проходят, а канал отваливается через ~5 с (page timeout). Единственный
    признак живой связи — кадр от самого бота.

    Писать при ожидании обязательно: HC-06 держит соединение только при
    двустороннем трафике, на одностороннем линк рвётся за ~5.2 с (см.
    openspec/specs/bluetooth-telemetry). Поэтому probe повторяется на каждом
    такте — это те же heartbeat-команды, что пойдут и дальше.

    on_tick(elapsed) вызывается на каждом такте — по нему панель рисует
    прогресс ожидания и проверяет клавишу выхода.
    """
    probe_bytes = probe.encode()
    rx = b""
    empty = 0
    start = time.monotonic()
    deadline = start + timeout
    while True:
        if on_tick is not None:
            on_tick(time.monotonic() - start)
        try:
            write_all(fd, probe_bytes, timeout=0.2)
        except OSError:
            return None
        r, _, _ = select.select([fd], [], [], HEARTBEAT_MS / 1000.0)
        if fd in r:
            try:
                acks, rx, got_empty = read_ack_lines(fd, rx)
            except OSError:
                return None
            if acks:
                return acks[-1]
            if got_empty:
                empty += got_empty
                if empty >= MAX_EMPTY_READS:
                    return None
                time.sleep(EMPTY_READ_PAUSE_S)
        if time.monotonic() >= deadline:
            return None


def open_serial(port, probe=STOP_COMMAND, on_tick=None, timeout=None):
    """Открывает порт и возвращает fd только после первого ack от бота.

    TimeoutError — порт открылся, но бот не ответил за timeout (по умолчанию
    LINK_TIMEOUT_S); OSError — открыть узел не удалось. В обоих случаях
    дескриптор закрыт и глобальное состояние не тронуто.
    """
    global serial_fd
    wait_s = LINK_TIMEOUT_S if timeout is None else timeout
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        configure_port(fd)
        if wait_first_ack(fd, probe, wait_s, on_tick) is None:
            raise TimeoutError(port)
    except Exception:
        close_port(fd)
        raise
    serial_fd = fd
    return fd


def read_key(fd):
    data = os.read(fd, 1)
    if data == b"\x1b":
        rest = b""
        while len(rest) < 2:
            r, _, _ = select.select([sys.stdin], [], [], 0.05)
            if not r:
                break
            chunk = os.read(fd, 1)
            if not chunk:
                break
            rest += chunk
        return data + rest
    return data


def clamp(value):
    return max(CLAMP_MIN, min(CLAMP_MAX, value))


FOOTER_HINTS = "lin: ↑/↓ · ang: ←/→ · Space — пауза · q — выход"


def draw_panel(ring, linear_pct, angular_pct, footer):
    sys.stdout.write(render_panel(status_line(linear_pct, angular_pct),
                                  ring.items(), footer, terminal_cols()))
    sys.stdout.flush()


def run(fd, state, ring):
    paused = state["paused"]
    last_sent = 0.0
    rx = b""
    empty_reads = 0
    draw_panel(ring, state["linear"], state["angular"], FOOTER_HINTS)
    while True:
        now = time.monotonic()
        if now - last_sent >= HEARTBEAT_MS / 1000.0:
            # Каждый heartbeat — максимум одна ступень рампы.
            out_linear, out_angular = advance_ramp(state)
            send_command(fd, out_linear, out_angular)
            last_sent = now

        timeout = max(0.0, last_sent + HEARTBEAT_MS / 1000.0 - now)
        r, _, _ = select.select([sys.stdin, fd], [], [], timeout)
        now = time.monotonic()

        if fd in r:
            new_acks = False
            try:
                acks, rx, empty = read_ack_lines(fd, rx)
            except OSError as exc:
                raise LinkLost() from exc
            if acks:
                empty_reads = 0
                for ack in acks:
                    ring.push(ack)
                new_acks = True
            elif empty:
                # Пустое чтение после готовности select() штатно для VMIN=0, но
                # серия подряд означает, что канал закрыт и данных не будет.
                # Пауза не даёт крутиться на EOF со скоростью процессора.
                empty_reads += empty
                if empty_reads >= MAX_EMPTY_READS:
                    raise LinkLost()
                time.sleep(EMPTY_READ_PAUSE_S)
            if new_acks and not paused:
                draw_panel(ring, state["linear"], state["angular"], FOOTER_HINTS)

        if sys.stdin in r:
            key = read_key(sys.stdin.fileno())
            if key == SPACE:
                paused = not paused
                state["paused"] = paused
                # Первый шаг — сразу, дальше — по heartbeat. На паузе цель
                # рампы ноль, поэтому прошивка остаётся в Run и удерживает
                # ноль через PID; stop/power_stop не используются.
                out_linear, out_angular = advance_ramp(state)
                send_command(fd, out_linear, out_angular)
                if not paused:
                    draw_panel(ring, state["linear"], state["angular"], FOOTER_HINTS)
                last_sent = time.monotonic()
            elif key in (b"q", b"Q", b"\x03"):
                # \x03 = Ctrl+C: в raw-режиме терминала ISIG отключён, поэтому
                # Ctrl+C приходит как обычный байт 0x03, а не как SIGINT.
                return
            elif not paused:
                # Решение о немедленной отправке принимаем до изменения цели:
                # если рампа уже идёт (current != old target), стрелка только
                # обновляет цель, и шаг уйдёт на очередном heartbeat.
                ramping = (state["ramp_linear"] != state["linear"] or
                           state["ramp_angular"] != state["angular"])
                if adjust_target(key, state):
                    if not ramping:
                        # Вне рампы сохраняем прежнюю мгновенную реакцию.
                        state["ramp_linear"] = state["linear"]
                        state["ramp_angular"] = state["angular"]
                        send_command(fd, state["linear"], state["angular"])
                        last_sent = time.monotonic()
                    draw_panel(ring, state["linear"], state["angular"], FOOTER_HINTS)


def adjust_target(key, state):
    """Меняет хранимую цель по стрелке. Возвращает True, если цель изменилась.

    Используется в ожидании связи: пока канала нет, отправлять нечего, но
    нажатия не должны пропадать — иначе за 30 с ожидания пользователь наберёт
    команду, а увидит ноль.
    """
    if state.get("paused"):
        return False
    if key in KEY_UP:
        state["linear"] = clamp(state["linear"] + STEP_PCT)
    elif key in KEY_DOWN:
        state["linear"] = clamp(state["linear"] - STEP_PCT)
    elif key in KEY_LEFT:
        state["angular"] = clamp(state["angular"] + STEP_PCT)
    elif key in KEY_RIGHT:
        state["angular"] = clamp(state["angular"] - STEP_PCT)
    else:
        return False
    return True


def wait_for_link(port, state, ring):
    """Единая петля подключения для старта и реконнекта.

    Повторяет открытие с паузой RECONNECT_DELAY_S, пока не истечёт окно
    CONNECT_WINDOW_S. Решение принимает время, а не число попыток: канал
    поднимается лениво 5-20 с, и «5 попыток по 0.5 с» этот подъём не
    покрывали. Возвращает fd; UserQuit — если пользователь вышел; TimeoutError
    — если окно истекло.
    """
    started = time.monotonic()
    deadline = started + CONNECT_WINDOW_S
    last_error = None
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(port) from last_error

        def on_tick(_elapsed):
            # Прогресс считаем от начала всего окна, а не попытки: панель
            # не должна на каждой попытке начинать счёт с нуля.
            elapsed = time.monotonic() - started
            left = max(0.0, CONNECT_WINDOW_S - elapsed)
            draw_panel(ring, state["linear"], state["angular"],
                       "Подключение к {}: {:.0f} с из {:.0f} ...\n"
                       "lin {:+.0f}%  ang {:+.0f}%  ·  q — выход"
                       .format(port, elapsed, left,
                               state["linear"], state["angular"]))
            while select.select([sys.stdin], [], [], 0)[0]:
                key = read_key(sys.stdin.fileno())
                if key in (b"q", b"Q", b"\x03"):
                    raise UserQuit()
                # Канала ещё нет, отправлять некуда, но нажатие не теряем:
                # цель копится и видна в панели. После подключения рампа
                # поднимет уставку от нуля постепенно, а не рывком.
                adjust_target(key, state)

        try:
            fd = open_serial(port,
                             probe=format_command(*outgoing_speed(state)),
                             on_tick=on_tick,
                             # Попытка не должна перелетать окно: иначе
                             # последняя попытка ждёт свои 5 с уже после
                             # того, как время вышло.
                             timeout=min(LINK_TIMEOUT_S, remaining))
        except (TimeoutError, OSError) as exc:
            last_error = exc
            # Узел отсутствует или недоступен — повтор не поможет, его
            # создаёт только `sudo rfcomm bind`. Такие ошибки отдаём сразу.
            if isinstance(exc, OSError) and exc.errno in (
                    errno.ENOENT, errno.EACCES, errno.EPERM, errno.ENODEV):
                raise
            pause = min(RECONNECT_DELAY_S, deadline - time.monotonic())
            if pause > 0:
                time.sleep(pause)
            continue
        # Пока канала не было, нажатия копились в цели, а рампа стояла на
        # нуле. Поднимаем её от нуля, чтобы бот не получил рывок на первой же
        # посылке после подключения.
        state["ramp_linear"] = 0.0
        state["ramp_angular"] = 0.0
        return fd


def main():
    global serial_fd
    parser = argparse.ArgumentParser(
        description="Консольный пульт управления ботом через HC-06")
    parser.add_argument("port", help="последовательный порт, например /dev/rfcomm0")
    args = parser.parse_args()

    if not sys.stdin.isatty():
        sys.stderr.write("Ошибка: требуется интерактивный терминал (stdin не TTY)\n")
        return 1

    old_attrs = termios.tcgetattr(sys.stdin.fileno())
    # linear/angular — сохранённая (допаузная) цель; ramp_* — последняя
    # реально отправленная уставка, которую двигает ограничитель шага.
    state = {"linear": 0.0, "angular": 0.0,
             "ramp_linear": 0.0, "ramp_angular": 0.0,
             "paused": False}
    ring = TelemetryRing()
    try:
        tty.setraw(sys.stdin.fileno())
        screen_on()

        connected = False
        while True:
            if not connected:
                try:
                    fd = wait_for_link(args.port, state, ring)
                except UserQuit:
                    return 0
                except TimeoutError:
                    draw_panel(ring, state["linear"], state["angular"],
                               "Ошибка: за {:.0f} с бот не ответил ни одним ack через {}.\n"
                               "Проверь:\n"
                               "  - бот включён и HC-06 спарен с ПК (PIN 1234);\n"
                               "  - канал привязан: sudo rfcomm bind 0 <MAC> 1;\n"
                               "  - прошивка шлёт телеметрию (без неё связи не будет)."
                               .format(CONNECT_WINDOW_S, args.port))
                    time.sleep(1.2)
                    return 1
                except OSError as exc:
                    draw_panel(ring, state["linear"], state["angular"],
                               "Ошибка: не удалось открыть порт {}: {}".format(args.port, exc))
                    time.sleep(1.2)
                    return 1
                connected = True

            draw_panel(ring, state["linear"], state["angular"],
                       "Связь есть. Ожидание команд...")
            try:
                run(fd, state, ring)
                return 0
            except LinkLost:
                draw_panel(ring, state["linear"], state["angular"],
                           "Связь потеряна, переподключение...")
                shutdown()
                # За время обрыва watchdog остановил робота, поэтому рампу
                # безопасно перезапустить с нуля. Сохранённая цель остаётся.
                state["ramp_linear"] = 0.0
                state["ramp_angular"] = 0.0
                connected = False
                # Новое соединение — мёртвую телеметрию старой линии не
                # смешиваем со свежей.
                ring.clear()
    except KeyboardInterrupt:
        # Финальный stop и закрытие порта делает shutdown() в finally.
        pass
    finally:
        screen_off()
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_attrs)
        shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())