"""Eurodomest / LSC HDMI Sync Box (2. gen, T1-U / BK7238) - komponent ESPHome."""

from ipaddress import IPv4Address

from esphome import pins
import esphome.codegen as cg
from esphome.components import binary_sensor, sensor, socket, switch, text_sensor
from esphome.components.light.effects import register_addressable_effect
from esphome.components.light.types import AddressableLightEffect
import esphome.config_validation as cv
from esphome.const import (
    CONF_ADDRESS,
    CONF_BRIGHTNESS,
    CONF_ENABLE_PIN,
    CONF_ID,
    CONF_INVERTED,
    CONF_GAMMA_CORRECT,
    CONF_MODE,
    CONF_NAME,
    CONF_NUMBER,
    CONF_PORT,
)

CODEOWNERS = ["@mati"]
DEPENDENCIES = ["libretiny"]
AUTO_LOAD = ["sensor", "binary_sensor", "text_sensor", "socket", "switch"]

syncbox_ns = cg.esphome_ns.namespace("syncbox")
SyncBox = syncbox_ns.class_("SyncBox", cg.Component)
SyncBoxVideoEffect = syncbox_ns.class_("SyncBoxVideoEffect", AddressableLightEffect)
SyncBoxSatellitesSwitch = syncbox_ns.class_("SyncBoxSatellitesSwitch", switch.Switch, cg.Component)

CONF_SYNCBOX_ID = "syncbox_id"
CONF_LAYOUT = "layout"
CONF_LEFT = "left"
CONF_TOP = "top"
CONF_RIGHT = "right"
CONF_BOTTOM = "bottom"
CONF_START_CORNER = "start_corner"
CONF_DIRECTION = "direction"
CONF_COLOR_ORDER = "color_order"
CONF_VIDEO = "video"
CONF_AMBILIGHT = "ambilight"
CONF_DITHERING_SWITCH = "dithering_switch"
CONF_INTERPOLATION_SWITCH = "interpolation_switch"

# Conservative budget based on BK7238 measurements with 28 zones at 800 Hz.
ZONE_UPDATES_PER_SECOND = 28 * 700
MAX_RENDER_HZ = 800
MIN_DITHER_HZ = 300
MIN_INTERPOLATION_HZ = 120
CONF_ENABLED = "enabled"
CONF_SPI_MODE = "spi_mode"
CONF_FRAME_SIZE = "frame_size"
CONF_GRID_WIDTH = "grid_width"
CONF_GRID_HEIGHT = "grid_height"
CONF_PIXEL_ORDER = "pixel_order"
CONF_DEPTH = "depth"
CONF_SMOOTHING = "smoothing"
CONF_SMOOTHING_MS = "smoothing_ms"
CONF_SATURATION = "saturation"
CONF_LETTERBOX_DETECTION = "letterbox_detection"
CONF_SIGNAL_TIMEOUT = "signal_timeout"
CONF_LOG_FRAMES = "log_frames"
CONF_INNER_MIX = "inner_mix"
CONF_INNER_DIM = "inner_dim"
CONF_INTERPOLATION = "interpolation"
CONF_INPUT_FPS = "input_fps"
CONF_HDMI_SIGNAL = "hdmi_signal"
CONF_RESET_TIME = "reset_time"
CONF_REFRESH_INTERVAL = "refresh_interval"
CONF_WHITE_BALANCE = "white_balance"
CONF_RED = "red"
CONF_GREEN = "green"
CONF_BLUE = "blue"
CONF_BLACK_LEVEL = "black_level"
CONF_WHITE_LEVEL = "white_level"
CONF_AVERAGE_COLOR = "average_color"
CONF_SATELLITES = "satellites"
CONF_SATELLITES_SWITCH = "satellites_switch"
CONF_LEDS = "leds"
CONF_MAX_FPS = "max_fps"
CONF_WALLS = "walls"
CONF_TRANSITION = "transition"
CONF_GAMMA = "gamma"
CONF_BLUR = "blur"

# co dostaje satelita (patrz SatelliteMode w syncbox.h)
SATELLITE_MODES = {
    "average": 0,
    "mirror": 1,
    "left": 2,
    "top": 3,
    "right": 4,
    "bottom": 5,
    "full": 6,  # whole HDMI grid in one datagram
    "room": 7,  # obwod pokoju: kolory krawedzi ekranu rozlozone po scianach (patrz walls)
}

# Sciany pokoju, patrzac w strone TV, w kolejnosci obwodu ekranu: lewa sciana = lewy bok obrazu (od tylu pokoju do
# przodu = od dolu do gory obrazu), front (sciana z TV) = gorna krawedz (od lewej do prawej), prawa = prawy bok (od
# przodu do tylu = od gory do dolu), back (sciana za widzem) = dolna krawedz (od prawej do lewej).
WALLS = ["left", "front", "right", "back"]

CORNERS = {
    "bottom_left": 0,
    "top_left": 1,
    "top_right": 2,
    "bottom_right": 3,
}
DIRECTIONS = {"clockwise": True, "counter_clockwise": False}
ORDERS = {
    "RGB": (0, 1, 2),
    "RBG": (0, 2, 1),
    "GRB": (1, 0, 2),
    "GBR": (1, 2, 0),
    "BRG": (2, 0, 1),
    "BGR": (2, 1, 0),
}


def zone_count(layout):
    return sum(layout[side] for side in (CONF_LEFT, CONF_TOP, CONF_RIGHT, CONF_BOTTOM))


def _render_rate(layout):
    return min(MAX_RENDER_HZ, ZONE_UPDATES_PER_SECOND // zone_count(layout))


def _validate_layout(value):
    if not zone_count(value):
        raise cv.Invalid("Configure at least one addressable zone in syncbox.layout")
    if value[CONF_BOTTOM] == 0:
        start = value[CONF_START_CORNER]
        direction = value[CONF_DIRECTION]
        ok = (start == "bottom_left" and direction == "clockwise") or (
            start == "bottom_right" and direction == "counter_clockwise"
        )
        if not ok:
            raise cv.Invalid(
                "With a 3-sided mounting (bottom: 0) the strip starts at bottom_left "
                "(clockwise) or bottom_right (counter_clockwise)."
            )
    return value


LAYOUT_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.Optional(CONF_LEFT, default=7): cv.int_range(min=0, max=64),
            cv.Optional(CONF_TOP, default=14): cv.int_range(min=0, max=64),
            cv.Optional(CONF_RIGHT, default=7): cv.int_range(min=0, max=64),
            cv.Optional(CONF_BOTTOM, default=0): cv.int_range(min=0, max=64),
            cv.Optional(CONF_START_CORNER, default="bottom_left"): cv.one_of(
                *CORNERS, lower=True
            ),
            cv.Optional(CONF_DIRECTION, default="clockwise"): cv.one_of(
                *DIRECTIONS, lower=True
            ),
        }
    ),
    _validate_layout,
)

AMBILIGHT_SCHEMA = cv.Schema(
    {
        cv.Exclusive(CONF_SMOOTHING, "smoothing"): cv.float_range(min=0.0, max=0.99),
        cv.Exclusive(CONF_SMOOTHING_MS, "smoothing"): cv.int_range(min=0, max=500),
        cv.Optional(CONF_SATURATION, default=1.3): cv.float_range(min=0.0, max=3.0),
        cv.Optional(CONF_BRIGHTNESS, default=1.0): cv.percentage,
        cv.Optional(CONF_INTERPOLATION, default=True): cv.boolean,
        cv.Optional(CONF_BLACK_LEVEL, default=0): cv.int_range(min=0, max=200),
        cv.Optional(CONF_WHITE_LEVEL, default=255): cv.int_range(min=50, max=255),
        cv.Optional(CONF_WHITE_BALANCE, default={}): cv.Schema(
            {
                cv.Optional(CONF_RED, default=1.0): cv.float_range(min=0.0, max=2.0),
                cv.Optional(CONF_GREEN, default=1.0): cv.float_range(min=0.0, max=2.0),
                cv.Optional(CONF_BLUE, default=1.0): cv.float_range(min=0.0, max=2.0),
            }
        ),
        cv.Optional(CONF_GAMMA_CORRECT, default=1.0): cv.float_range(min=0.3, max=4.0),
    }
)

# Keep accepting the old video block when no shared block is supplied.
VIDEO_SCHEMA = cv.Schema(
    {
        cv.Optional(CONF_ENABLED, default=True): cv.boolean,
        cv.Optional(CONF_SPI_MODE, default=0): cv.int_range(min=0, max=3),
        cv.Optional(CONF_FRAME_SIZE, default=768): cv.int_range(min=3, max=8192),
        cv.Optional(CONF_GRID_WIDTH, default=16): cv.int_range(min=1, max=64),
        cv.Optional(CONF_GRID_HEIGHT, default=16): cv.int_range(min=1, max=64),
        cv.Optional(CONF_PIXEL_ORDER, default="RGB"): cv.one_of(*ORDERS, upper=True),
        cv.Optional(CONF_DEPTH, default=3): cv.int_range(min=1, max=8),
        cv.Optional(CONF_LETTERBOX_DETECTION, default=True): cv.boolean,
        cv.Optional(
            CONF_SIGNAL_TIMEOUT, default="1000ms"
        ): cv.positive_time_period_milliseconds,
        cv.Optional(CONF_LOG_FRAMES, default=False): cv.boolean,
        # doswietlenie ze srodka obrazu: 0 = wylaczone, 25% = krawedz swieci co najmniej 1/4 swiatla z glebi obrazu
        cv.Optional(CONF_INNER_MIX, default=0.0): cv.percentage,
        # przygaszanie przy ciemnym srodku: 0 = wylaczone, 100% = krawedz nie swieci jasniej niz obraz w glebi
        cv.Optional(CONF_INNER_DIM, default=0.0): cv.percentage,
    }
).extend(AMBILIGHT_SCHEMA)


def _validate_address(value):
    try:
        return str(IPv4Address(cv.string_strict(value)))
    except ValueError as exc:
        raise cv.Invalid("address: give the receiver's IPv4 address (e.g. 192.168.1.50)") from exc


def _validate_wall(value):
    if not isinstance(value, dict) or len(value) != 1:
        raise cv.Invalid("walls: each entry is one wall with its LED count, e.g. '- left: 16'")
    ((wall, leds),) = value.items()
    return {cv.one_of(*WALLS, lower=True)(wall): cv.int_range(min=1, max=170)(leds)}


def _validate_satellite(config):
    walls = config.get(CONF_WALLS)
    if config[CONF_MODE] != "room":
        if walls:
            raise cv.Invalid("walls: only for mode: room")
        return config
    if not walls:
        raise cv.Invalid("mode: room needs a walls list (walls in the order of the lamp strip, from its first LED)")
    idx = [WALLS.index(next(iter(w))) for w in walls]
    # kierunek na kazdej scianie wynika z nastepnej sciany na liscie (dla ostatniej: z poprzedniej)
    steps = [(b - a) % 4 for a, b in zip(idx, idx[1:])]
    if any(st not in (1, 3) for st in steps):
        raise cv.Invalid("walls: consecutive entries must be adjacent walls (e.g. back, left, front, right)")
    steps = steps + [steps[-1] if steps else 1]
    segs = []
    for w, i, st in zip(walls, idx, steps):
        leds = next(iter(w.values()))
        segs.append((float(i), float(i + 1), leds) if st == 1 else (float(i + 1), float(i), leds))
    total = sum(sg[2] for sg in segs)
    if total > 170:
        raise cv.Invalid("walls: at most 170 LEDs in total")
    config = dict(config)
    config[CONF_LEDS] = total
    config["_segments"] = segs
    return config


# A satellite receives exactly three raw RGB bytes per configured pixel.
SATELLITE_SCHEMA = cv.All(cv.Schema(
    {
        cv.Optional(CONF_NAME, default=""): cv.string,
        cv.Required(CONF_ADDRESS): _validate_address,
        cv.Optional(CONF_PORT, default=19446): cv.port,
        cv.Optional(CONF_MODE, default="average"): cv.one_of(
            *SATELLITE_MODES, lower=True
        ),
        cv.Optional(CONF_LEDS, default=1): cv.int_range(min=1, max=170),
        cv.Optional(CONF_BRIGHTNESS, default=1.0): cv.percentage,
        cv.Optional(CONF_MAX_FPS, default=30): cv.int_range(min=1, max=60),
        cv.Optional(CONF_WALLS): cv.ensure_list(_validate_wall),
        # stala czasowa dochodzenia lampy do nowego koloru (0ms = bez wygladzania); nie dotyczy mode: full
        cv.Optional(CONF_TRANSITION, default="300ms"): cv.All(
            cv.positive_time_period_milliseconds, cv.Range(max=cv.TimePeriod(seconds=10))
        ),
        # gamma, ktora odbiornik sam naklada na odebrane wartosci (swiatla ESPHome: 2.8, chyba ze maja gamma_correct);
        # box wysyla wtedy wartosci zakodowane odwrotnie. 1.0 = wartosci wprost jak dla tasmy (odbiornik bez gammy).
        cv.Optional(CONF_GAMMA, default=1.0): cv.float_range(min=1.0, max=4.0),
        # mode: room - rozmycie wzdluz tasmy lampy: srednia z tylu sasiednich diod z kazdej strony, liczona dwa razy
        # (0 = bez). Wieksza wartosc = mniej szczegolow, lagodniejsze przejscia miedzy scianami.
        cv.Optional(CONF_BLUR, default=0): cv.int_range(min=0, max=40),
    }
), _validate_satellite)

SyncBoxOutputSwitch = syncbox_ns.class_("SyncBoxOutputSwitch", switch.Switch, cg.Component)
OUTPUT_SWITCH_SCHEMA = switch.switch_schema(
    SyncBoxOutputSwitch, block_inverted=True, default_restore_mode="RESTORE_DEFAULT_ON",
    entity_category="config",
).extend(cv.COMPONENT_SCHEMA)


def _output_options(config):
    # Remove unavailable entities before ESPHome resolves IDs and automations.
    rate = _render_rate(config[CONF_LAYOUT])
    if rate < MIN_DITHER_HZ:
        config.pop(CONF_DITHERING_SWITCH, None)
    if rate < MIN_INTERPOLATION_HZ:
        config.pop(CONF_INTERPOLATION_SWITCH, None)
    return config


def _network_sockets(config):
    socket.consume_sockets(1, "syncbox_raw_udp", socket.SocketType.UDP)(config)
    if config[CONF_SATELLITES]:
        for sat in config[CONF_SATELLITES]:
            mode = sat[CONF_MODE]
            if mode in (CONF_LEFT, CONF_TOP, CONF_RIGHT, CONF_BOTTOM) and config[CONF_LAYOUT][mode] == 0:
                raise cv.Invalid(f"Satellite mode {mode} needs a strip with sections on that side")
            if mode == "full":
                video = config[CONF_VIDEO]
                if not video[CONF_ENABLED]:
                    raise cv.Invalid("Satellite mode full needs HDMI capture enabled")
                if video[CONF_GRID_WIDTH] * video[CONF_GRID_HEIGHT] > 480:
                    raise cv.Invalid("Satellite mode full must fit in one UDP packet (up to 480 RGB pixels)")
        socket.consume_sockets(1, "syncbox_satellites", socket.SocketType.UDP)(config)
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(SyncBox),
            cv.Optional(
                CONF_REFRESH_INTERVAL, default="1s"
            ): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_SATELLITES, default=[]): cv.ensure_list(SATELLITE_SCHEMA),
            cv.Optional(CONF_SATELLITES_SWITCH, default={"name": "UDP RAW: Satellites", "entity_category": "config"}): (
                switch.switch_schema(SyncBoxSatellitesSwitch, block_inverted=True, default_restore_mode="RESTORE_DEFAULT_ON")
                .extend(cv.COMPONENT_SCHEMA)
            ),
            cv.Optional(CONF_AVERAGE_COLOR): text_sensor.text_sensor_schema(),
            cv.Optional(
                CONF_ENABLE_PIN, default={CONF_NUMBER: "P24", CONF_INVERTED: True}
            ): pins.gpio_output_pin_schema,
            cv.Optional(CONF_LAYOUT, default={}): LAYOUT_SCHEMA,
            cv.Optional(CONF_COLOR_ORDER, default="BRG"): cv.one_of(*ORDERS, upper=True),
            cv.Optional(
                CONF_RESET_TIME, default="300us"
            ): cv.positive_time_period_microseconds,
            cv.Optional(CONF_VIDEO, default={}): VIDEO_SCHEMA,
            cv.Optional("udp_port", default=5568): cv.port,
            cv.Optional("udp_timeout", default="1s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_AMBILIGHT): AMBILIGHT_SCHEMA,
            cv.Optional(CONF_DITHERING_SWITCH): OUTPUT_SWITCH_SCHEMA,
            cv.Optional(CONF_INTERPOLATION_SWITCH): OUTPUT_SWITCH_SCHEMA,
            cv.Optional("source_transition", default="250ms"): cv.All(
                cv.positive_time_period_milliseconds, cv.Range(max=cv.TimePeriod(seconds=5))
            ),
            cv.Optional(CONF_INPUT_FPS): sensor.sensor_schema(
                unit_of_measurement="fps",
                accuracy_decimals=1,
            ),
            cv.Optional(CONF_HDMI_SIGNAL): binary_sensor.binary_sensor_schema(),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    cv.only_on(["bk72xx"]),
    _output_options,
    _network_sockets,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_udp_port(config["udp_port"]))
    cg.add(var.set_udp_timeout(config["udp_timeout"]))
    rate = _render_rate(config[CONF_LAYOUT])
    cg.add(var.set_output_limits(rate, rate >= MIN_DITHER_HZ, rate >= MIN_INTERPOLATION_HZ))
    for key in (CONF_INTERPOLATION_SWITCH, CONF_DITHERING_SWITCH):
        if key in config:
            control = await switch.new_switch(config[key])
            await cg.register_component(control, config[key])
            cg.add(control.set_output(var, key == CONF_DITHERING_SWITCH))
    cg.add(var.set_source_transition(config["source_transition"]))

    pin = await cg.gpio_pin_expression(config[CONF_ENABLE_PIN])
    cg.add(var.set_enable_pin(pin))

    lay = config[CONF_LAYOUT]
    cg.add(
        var.set_sides(lay[CONF_LEFT], lay[CONF_TOP], lay[CONF_RIGHT], lay[CONF_BOTTOM])
    )
    cg.add(var.set_start_corner(CORNERS[lay[CONF_START_CORNER]]))
    cg.add(var.set_clockwise(DIRECTIONS[lay[CONF_DIRECTION]]))

    o = ORDERS[config[CONF_COLOR_ORDER]]
    cg.add(var.set_color_order(o[0], o[1], o[2]))
    cg.add(var.set_reset_time(config[CONF_RESET_TIME]))
    cg.add(var.set_refresh_interval(config[CONF_REFRESH_INTERVAL]))

    if config[CONF_SATELLITES]:
        cg.add_define("SYNCBOX_SATELLITES")
        switch_config = config[CONF_SATELLITES_SWITCH]
        satellites_switch = await switch.new_switch(switch_config)
        await cg.register_component(satellites_switch, switch_config)
        cg.add(satellites_switch.set_parent(var))
        for sat in config[CONF_SATELLITES]:
            cg.add(
                var.add_satellite(
                    sat[CONF_NAME],
                    sat[CONF_ADDRESS],
                    sat[CONF_PORT],
                    SATELLITE_MODES[sat[CONF_MODE]],
                    sat[CONF_LEDS],
                    sat[CONF_BRIGHTNESS],
                    sat[CONF_MAX_FPS],
                    sat[CONF_TRANSITION].total_milliseconds,
                    sat[CONF_GAMMA],
                )
            )
            for u0, u1, leds in sat.get("_segments", []):
                cg.add(var.add_satellite_segment(u0, u1, leds))
            if sat[CONF_MODE] == "room":
                # tasma lampy zamknieta w petle (wszystkie cztery sciany): rozmycie przechodzi przez jej poczatek
                closed = len({next(iter(w)) for w in sat[CONF_WALLS]}) == 4
                cg.add(var.set_satellite_blur(sat[CONF_BLUR], closed))
    if CONF_AVERAGE_COLOR in config:
        t = await text_sensor.new_text_sensor(config[CONF_AVERAGE_COLOR])
        cg.add(var.set_average_color_sensor(t))

    v = config[CONF_VIDEO]
    common = config.get(CONF_AMBILIGHT, v)
    cg.add(var.set_video_enabled(v[CONF_ENABLED]))
    cg.add(var.set_spi_mode(v[CONF_SPI_MODE]))
    cg.add(var.set_frame_size(v[CONF_FRAME_SIZE]))
    cg.add(var.set_grid(v[CONF_GRID_WIDTH], v[CONF_GRID_HEIGHT]))
    # pixel_order opisuje kolejnosc bajtow w klatce (np. GRB = bajt0 to G);
    # komponent potrzebuje pozycji kanalow R, G, B, czyli permutacji odwrotnej
    po = ORDERS[v[CONF_PIXEL_ORDER]]
    inv = [0, 0, 0]
    for pos, chan in enumerate(po):
        inv[chan] = pos
    cg.add(var.set_pixel_order(inv[0], inv[1], inv[2]))
    cg.add(var.set_depth(v[CONF_DEPTH]))
    if CONF_SMOOTHING_MS in common:
        cg.add(var.set_smoothing_ms(common[CONF_SMOOTHING_MS]))
    elif CONF_SMOOTHING in common:
        cg.add(var.set_smoothing(common[CONF_SMOOTHING]))
    cg.add(var.set_saturation(common[CONF_SATURATION]))
    cg.add(var.set_video_brightness(common[CONF_BRIGHTNESS]))
    cg.add(var.set_letterbox_detection(v[CONF_LETTERBOX_DETECTION]))
    cg.add(var.set_signal_timeout(v[CONF_SIGNAL_TIMEOUT]))
    cg.add(var.set_log_frames(v[CONF_LOG_FRAMES]))
    cg.add(var.set_inner_mix(v[CONF_INNER_MIX]))
    cg.add(var.set_inner_dim(v[CONF_INNER_DIM]))
    cg.add(var.set_interpolation(common[CONF_INTERPOLATION]))
    cg.add(var.set_video_levels(common[CONF_BLACK_LEVEL], common[CONF_WHITE_LEVEL]))
    wb = common[CONF_WHITE_BALANCE]
    cg.add(var.set_white_balance(wb[CONF_RED], wb[CONF_GREEN], wb[CONF_BLUE]))
    cg.add(var.set_video_gamma(common[CONF_GAMMA_CORRECT]))

    if v[CONF_ENABLED]:
        # Sterownik SPI slave z DMA jest w SDK Bekena, ale LibreTiny ma go wylaczonego.
        # To ten sam mechanizm, ktorym ESPHome wylacza BLE (custom_options.sys_config#h).
        cg.add_platformio_option(
            "custom_options.sys_config#h",
            ["CFG_USE_SPI=1", "CFG_USE_SPI_DMA_SLAVE=1"],
        )
        cg.add_define("SYNCBOX_VIDEO")

    if CONF_INPUT_FPS in config:
        s = await sensor.new_sensor(config[CONF_INPUT_FPS])
        cg.add(var.set_input_fps_sensor(s))
    if CONF_HDMI_SIGNAL in config:
        b = await binary_sensor.new_binary_sensor(config[CONF_HDMI_SIGNAL])
        cg.add(var.set_signal_sensor(b))


# The effect enables source selection. The light keeps its saved color for standby.
@register_addressable_effect(
    "syncbox_video",
    SyncBoxVideoEffect,
    "Ambilight",
    {
        cv.GenerateID(CONF_SYNCBOX_ID): cv.use_id(SyncBox),
    },
)
async def syncbox_video_effect_to_code(config, effect_id):
    parent = await cg.get_variable(config[CONF_SYNCBOX_ID])
    effect = cg.new_Pvariable(effect_id, config[CONF_NAME])
    cg.add(effect.set_parent(parent))
    return effect
