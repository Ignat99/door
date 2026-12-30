import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional

# Словарь отображения глаголов Тамашек (имперфектив) в сигналы HSM
VERB_TO_EVENT = {
    "ad ăhwəy": "EV_START_FWD",
    "ad ăqqəl": "EV_START_REV",
    "ad əbdəd": "EV_STOP",
    "ad ăyšəd": "EV_HW_FAULT",
    "ad ərkən": "EV_ESTOP",
    "ad əkən":  "EV_RESET",
}

@dataclass
class Transition:
    event: str
    target: str
    qualifier: Optional[str] = None

@dataclass
class StateNode:
    name: str
    parent: str = "Hsm_Top"
    entry_code: Optional[str] = None
    exit_code: Optional[str] = None
    init_target: Optional[str] = None
    transitions: List[Transition] = field(default_factory=list)

@dataclass
class HsmModel:
    name: str = ""
    context_vars: List[tuple] = field(default_factory=list)
    initial_state: str = ""
    states: Dict[str, StateNode] = field(default_factory=dict)

def parse_tamasheq_dsl(dsl_text: str) -> HsmModel:
    model = HsmModel()
    current_state: Optional[StateNode] = None

    # Регулярное выражение для 4-позиционной фразы:
    # [Поз.1: Источник] a [Поз.2: ad + глагол] [Поз.3: Цель] [Поз.4: Квалификатор]?
    trans_pattern = re.compile(
        r"^(\w+)\s+a\s+(ad\s+\S+)\s+(\w+)(?:\s+(\S+))?$"
    )

    for raw_line in dsl_text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue

        # 1. Заголовок контроллера: Amănokal n-<Name>:
        if line.startswith("Amănokal n-"):
            model.name = line.split("n-")[1].rstrip(":")
            continue

        # 2. Контекстная память: ila <type> <name> = <val>
        if line.startswith("ila "):
            parts = line[4:].split("=")
            decl = parts[0].strip().split()
            val = parts[1].strip()
            model.context_vars.append((decl[0], decl[1], val))
            continue

        # 3. Объявление состояния и родителя: dăy <Parent> -> <State>:
        if line.startswith("dăy "):
            header = line[4:].rstrip(":")
            parent, state_name = [x.strip() for x in header.split("->")]
            current_state = StateNode(name=state_name, parent=parent)
            model.states[state_name] = current_state
            continue

        # 4. Начальный переход: izzar ad iggəš <Target>
        if line.startswith("izzar ad iggəš "):
            target = line.replace("izzar ad iggəš ", "").strip()
            if current_state is None:
                model.initial_state = target
            else:
                current_state.init_target = target
            continue

        # 5. Действия входа/выхода: SIG_ENTRY -> ad ăg "..." / SIG_EXIT -> ad əkkəs "..."
        if line.startswith("SIG_ENTRY"):
            code = re.search(r'"(.*)"', line).group(1)
            current_state.entry_code = code
            continue

        if line.startswith("SIG_EXIT"):
            code = re.search(r'"(.*)"', line).group(1)
            current_state.exit_code = code
            continue

        # 6. Переходы: <Source> a ad <Verb> <Target> [Qualifier]
        match = trans_pattern.match(line)
        if match and current_state:
            src, verb, target, qual = match.groups()
            if src != current_state.name:
                raise ValueError(f"Источник '{src}' не совпадает с текущим состоянием '{current_state.name}'")
            event = VERB_TO_EVENT.get(verb)
            if not event:
                raise ValueError(f"Неизвестный глагол Тамашек: {verb}")
            current_state.transitions.append(Transition(event=event, target=target, qualifier=qual))

    return model

def generate_c_code(model: HsmModel) -> str:
    prefix = model.name.replace("Controller", "")
    lines = []

    # 1. Enum сигналов
    events = []
    for st in model.states.values():
        for tr in st.transitions:
            if tr.event not in events:
                events.append(tr.event)

    lines.append("enum AppSignals {")
    for i, ev in enumerate(events):
        suffix = " = SIG_USER," if i == 0 else ","
        lines.append(f"    {ev}{suffix}")
    lines.append("};\n")

    # 2. Структура контекста
    lines.append("typedef struct {")
    lines.append("    Hsm super; /* Наследование базовой структуры HSM */")
    for c_type, c_name, _ in model.context_vars:
        lines.append(f"    {c_type} {c_name}; /* Контекстная память автомата */")
    lines.append(f"}} {model.name};\n")

    # 3. Прототипы функций состояний
    lines.append(f"StateStatus {prefix}_Initial({model.name} *me, const Event *e);")
    for st_name in model.states:
        lines.append(f"StateStatus {prefix}_{st_name}({model.name} *me, const Event *e);")
    lines.append("")

    # 4. Начальное псевдо-состояние
    lines.append(f"StateStatus {prefix}_Initial({model.name} *me, const Event *e) {{")
    lines.append("    (void)e;")
    for _, c_name, c_val in model.context_vars:
        lines.append(f"    me->{c_name} = {c_val};")
    lines.append(f"    return TRAN(&{prefix}_{model.initial_state});")
    lines.append("}\n")

    # 5. Реализация обработчиков состояний
    for st in model.states.values():
        lines.append(f"StateStatus {prefix}_{st.name}({model.name} *me, const Event *e) {{")
        lines.append("    switch (e->sig) {")

        if st.entry_code:
            lines.append("        case SIG_ENTRY:")
            lines.append(f"            {st.entry_code}")
            lines.append("            return RET_HANDLED;\n")

        if st.init_target:
            lines.append("        case SIG_INIT:")
            lines.append(f"            return TRAN(&{prefix}_{st.init_target});\n")

        if st.exit_code:
            lines.append("        case SIG_EXIT:")
            lines.append(f"            {st.exit_code}")
            lines.append("            return RET_HANDLED;\n")

        # Группировка переходов с одинаковой целью и квалификатором
        grouped = {}
        for tr in st.transitions:
            key = (tr.target, tr.qualifier)
            grouped.setdefault(key, []).append(tr.event)

        for (target, qual), ev_list in grouped.items():
            for ev in ev_list:
                lines.append(f"        case {ev}:")
            if qual == "ăggên" and model.context_vars:
                # Модификатор 'ăggên' (много/увеличение) инкрементирует счётчик контекста
                var_name = model.context_vars[0][1]
                lines.append(f"            me->{var_name}++;")
            lines.append(f"            return TRAN(&{prefix}_{target});")

        lines.append("    }")
        parent_fn = "Hsm_Top" if st.parent == "Hsm_Top" else f"{prefix}_{st.parent}"
        lines.append(f"    return SUPER(&{parent_fn});")
        lines.append("}\n")

    return "\n".join(lines)

if __name__ == "__main__":
    sample_dsl = """
    Amănokal n-DriveController:
        ila uint32_t faultCount = 0
        izzar ad iggəš Operational

        dăy Hsm_Top -> Operational:
            SIG_ENTRY -> ad ăg "/* Включить питание силовой части */"
            SIG_EXIT  -> ad əkkəs "/* Безопасно обесточить привод при любом выходе из Operational */"
            izzar ad iggəš Idle

            Operational a ad ăyšəd Fault ăggên
            Operational a ad ərkən Fault ăggên

            dăy Operational -> Idle:
                Idle a ad ăhwəy Moving
                Idle a ad ăqqəl Reverse

            dăy Operational -> Moving:
                SIG_ENTRY -> ad ăg "/* Запустить ШИМ вперёд */"
                SIG_EXIT  -> ad əkkəs "/* Остановить ШИМ */"
                Moving a ad əbdəd Idle

            dăy Operational -> Reverse:
                SIG_ENTRY -> ad ăg "/* Запустить ШИМ назад */"
                SIG_EXIT  -> ad əkkəs "/* Остановить ШИМ */"
                Reverse a ad əbdəd Idle

        dăy Hsm_Top -> Fault:
            SIG_ENTRY -> ad ăg "/* Активировать аппаратный тормоз */"
            Fault a ad əkən Operational
    """

    hsm_ast = parse_tamasheq_dsl(sample_dsl)
    print(generate_c_code(hsm_ast))
