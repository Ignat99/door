import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

CONSONANT_ROOTS = {
    "taberăt": "TBR",
    "əššəɣəl": "SGL",
    "oɣəl":    "QL",
    "asikəl":  "SKL",
    "əṣṣarət": "DRT",
    "batu":    "BTW",
    "amtəll":  "MTL",
}

HORN_ORDINAL_TO_BIT: Dict[str, int] = {
    "əyyănən": 0,  # Первый рог седла (isək əyyăn)
    "əssinən": 1,  # Второй рог седла (iskawăn əssin)
    "kăraḍən": 2,  # Третий рог седла (iskawăn kăraḍ)
    "əkkoẓən": 3,  # Четвёртый рог седла (iskawăn əkkoẓ)
}

ORION_BELT_EXTERNALS: List[Tuple[str, str, str]] = [
    ("int32_t", "g_amanar_star1_shunt_ma",   "Звезда 1 пояса Ориона (Alnitak): ток шунта A0, мА"),
    ("int32_t", "g_amanar_star2_gyro_z_dps", "Звезда 2 пояса Ориона (Alnilam): угловая скорость Gyro_Z"),
    ("uint8_t", "g_amanar_star3_mag_closed", "Звезда 3 пояса Ориона (Mintaka): бирюзовый порог MAG"),
]

VERB_TO_EVENT: Dict[str, Tuple[int, str]] = {
    "ad ăwăḍ":  (0, "EV_PATH_END_A0_MAG"),   # Достигнут вираж A0 + бирюзовое небо
    "ad olăh":  (1, "EV_EEPROM_MATCH"),      # Профиль совпал с эталоном EEPROM
    "ad ăynəy": (2, "EV_EEPROM_NEW"),        # Обнаружен новый профиль (нужна запись)
    "ad ăhwəy": (3, "EV_CMD_CLOSE"),         # Команда на закрытие створок
    "ad okəy":  (4, "EV_MESH_STEP_OK"),      # Малый камень в зоне натяга шестерён
    "ad ăqqəl": (5, "EV_OBSTACLE_HIT"),      # Отскок головы верблюда (Gyro_Z < 0) / ток A0
    "ad əbdəd": (6, "EV_CLOSED_REACHED"),    # Штатный ночлег в конце следа
    "ad əglə":  (7, "EV_PASSERBY_GONE"),     # Путник ушёл (таймаут паузы истёк)
    "ad ăyšəd": (8, "EV_CRITICAL_FAULT"),    # Обрыв I2C или исчерпание 3 попыток
    "ad əknə":  (9, "EV_FAULT_RESET"),       # Сброс аварии кнопкой BUT
}


def normalize_dactylic(raw: str) -> str:
    s = raw.split("#")[0].strip()
    if not s:
        return ""
    s = s.replace("a-d_", "ad ")
    s = re.sub(r"(?<=[a-zA-ZăəɣšṣḍẓṭêîûâôĂƏƔŠṢḌẒṬ])-(?=[a-zA-ZăəɣšṣḍẓṭêîûâôĂƏƔŠṢḌẒṬ])", "", s)
    s = s.replace("dăy", "dăy ")
    return re.sub(r"\s+", " ", s).strip()


def parse_horn_bit(line: str) -> Optional[int]:
    if not line.startswith("iskəwən"):
        return None
    parts = line.split()
    if len(parts) < 2:
        return None
    return HORN_ORDINAL_TO_BIT.get(parts[1])


@dataclass
class Transition:
    verb: str
    ev_bit: int
    ev_name: str
    target: str
    qualifier: Optional[str] = None


@dataclass
class StateNode:
    name: str
    root: str
    parent: str
    entry_bit: Optional[int] = None
    exit_bit: Optional[int] = None
    transitions: List[Transition] = field(default_factory=list)


@dataclass
class HsmModel:
    name: str = "DoorBench"
    cnt_name: str = "cnt_mtl"
    use_orion_externals: bool = False
    initial_super: str = ""
    states: Dict[str, StateNode] = field(default_factory=dict)


def parse_tamasheq_dsl(dsl_text: str) -> HsmModel:
    model = HsmModel()
    curr: Optional[StateNode] = None
    lines = [normalize_dactylic(ln) for ln in dsl_text.splitlines()]
    lines = [ln for ln in lines if ln]

    nest_re = re.compile(r"^dăy\s+(\S+)\s+n-(\S+):$")
    i = 0
    while i < len(lines):
        line = lines[i]
        if line.startswith("Amănokal n-"):
            model.name = line.split("n-")[1].rstrip(":")
        elif line.startswith("wăla "):
            root = CONSONANT_ROOTS.get(line.split()[1], "MTL")
            model.cnt_name = f"cnt_{root.lower()}"
        elif "Ămănar" in line or "Amănar" in line:
            model.use_orion_externals = True
        elif line == "izzar ad iggəše" and i + 1 < len(lines):
            model.initial_super = lines[i + 1].split()[0].rstrip(":")
            i += 1
        elif m := nest_re.match(line):
            parent_raw, st_name = m.groups()
            parent = "Afălla" if parent_raw == "ăfălla" else parent_raw
            curr = StateNode(name=st_name, root=CONSONANT_ROOTS[st_name], parent=parent)
            model.states[st_name] = curr
        elif line.startswith("făl ugəš") and curr and i + 1 < len(lines):
            curr.entry_bit = parse_horn_bit(lines[i + 1])
            i += 1
        elif line.startswith("făl əzgăr") and curr and i + 1 < len(lines):
            curr.exit_bit = parse_horn_bit(lines[i + 1])
            i += 1
        elif curr and " ad " in line and i + 1 < len(lines):
            _, verb_part = line.split(" ad ", 1)
            verb = "ad " + verb_part.strip()
            tgt_line = lines[i + 1].split()
            tgt = tgt_line[0]
            qual = tgt_line[1] if len(tgt_line) > 1 else None
            if verb in VERB_TO_EVENT:
                bit, ev_name = VERB_TO_EVENT[verb]
                curr.transitions.append(Transition(verb, bit, ev_name, tgt, qual))
            i += 1
        i += 1
    return model


def generate_c99(model: HsmModel) -> str:
    out: List[str] = [
        "/* Generated from Tăsawit n-Taberăt (Tamasheq Ša HSM DSL) */",
        "#include <stdint.h>",
        "#include <stdbool.h>",
        "",
    ]

    if model.use_orion_externals:
        out.append("/* Внешние переменные пояса Ориона (etran kăraḍ n-Ămănar) */")
        for c_type, var_name, desc in ORION_BELT_EXTERNALS:
            out.append(f"extern volatile {c_type} {var_name}; /* {desc} */")
        out.append("")

    out.append("typedef enum {")
    seen_ev = {}
    for st in model.states.values():
        for tr in st.transitions:
            seen_ev[tr.ev_bit] = tr.ev_name
    for bit in sorted(seen_ev):
        out.append(f"    {seen_ev[bit]} = (1u << {bit}),")
    out.append(f"}} {model.name}_Event_t;")
    out.append("")

    out.append("typedef enum {")
    for st in model.states.values():
        out.append(f"    ST_{st.root}, /* {st.name} (parent: {st.parent}) */")
    out.append(f"}} {model.name}_State_t;")
    out.append("")

    out.extend([
        "typedef struct {",
        f"    {model.name}_State_t state;",
        "    uint8_t saddle_horns_mask; /* iskawăn n-tărik: биты активных рогов седла */",
        f"    uint8_t {model.cnt_name};",
        "    bool eeprom_dirty;",
        f"}} {model.name}_Hsm_t;",
        "",
        f"static void {model.name}_Enter({model.name}_Hsm_t *me, {model.name}_State_t next) {{",
        "    switch (next) {",
    ])

    for st in model.states.values():
        if st.entry_bit is not None:
            out.append(f"        case ST_{st.root}: me->saddle_horns_mask |= (1u << {st.entry_bit}); break;")
    out.extend([
        "        default: break;",
        "    }",
        "    me->state = next;",
        "}",
        "",
        f"static void {model.name}_Exit({model.name}_Hsm_t *me, {model.name}_State_t curr) {{",
        "    switch (curr) {",
    ])

    for st in model.states.values():
        if st.exit_bit is not None:
            out.append(f"        case ST_{st.root}: me->saddle_horns_mask &= ~(1u << {st.exit_bit}); break;")
    out.extend([
        "        default: break;",
        "    }",
        "}",
        "",
        f"void {model.name}_Init({model.name}_Hsm_t *me) {{",
        f"    me->{model.cnt_name} = 0u;",
        "    me->saddle_horns_mask = 0u;",
        "    me->eeprom_dirty = false;",
        f"    {model.name}_Enter(me, ST_{CONSONANT_ROOTS[model.initial_super]});",
        "}",
        "",
        f"void {model.name}_Dispatch({model.name}_Hsm_t *me, uint32_t ev_mask) {{",
        "    switch (me->state) {",
    ])

    for st in model.states.values():
        out.append(f"        case ST_{st.root}: {{")
        # Учёт иерархического перехода из суперсостояния əššəɣəl при критической аварии
        inherited = model.states.get(st.parent)
        all_trs = list(st.transitions)
        if inherited:
            all_trs.extend(inherited.transitions)

        for tr in all_trs:
            if tr.target not in CONSONANT_ROOTS:
                continue
            tgt_root = CONSONANT_ROOTS[tr.target]
            out.append(f"            if (ev_mask & {tr.ev_name}) {{")
            if tr.qualifier == "ăktăbən":
                out.append("                me->eeprom_dirty = true;")
            elif tr.qualifier == "ăggênən":
                out.append(f"                me->{model.cnt_name}++;")
            elif tr.qualifier == "kăraḍăn":
                out.append(f"                if (me->{model.cnt_name} >= 3u) {{")
                out.append(f"                    {model.name}_Exit(me, me->state);")
                out.append(f"                    {model.name}_Enter(me, ST_{tgt_root});")
                out.append("                    return;")
                out.append("                }")
                out.append("                break;")
            if st.root != tgt_root:
                out.append(f"                {model.name}_Exit(me, me->state);")
                out.append(f"                {model.name}_Enter(me, ST_{tgt_root});")
            out.append("                return;")
            out.append("            }")
        out.append("            break;")
        out.append("        }")

    out.extend([
        "        default: break;",
        "    }",
        "}",
    ])
    return "\n".join(out)
