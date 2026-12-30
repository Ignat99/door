import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional

# 1. Глаголы-события Тамашек (Позиция 2) -> индекс в шине events_vec
VERB_TO_EVENT_BIT = {
    "ad ăhwəy": (0, "EV_START_FWD"),
    "ad ăqqəl": (1, "EV_START_REV"),
    "ad əbdəd": (2, "EV_STOP"),
    "ad ăyšəd": (3, "EV_HW_FAULT"),
    "ad ərkən": (4, "EV_ESTOP"),
    "ad əkən":  (5, "EV_RESET"),
}

# 2. Числительные Тамашек (Позиция 4) -> индекс бита в outputs_vec (tihun)
TAMASHEQ_NUMERALS = {
    "əyyăn": 0, "əyyăt": 0,   # 1 -> бит 0 (pwr_stage_en)
    "əssin": 1, "sănatăt": 1, # 2 -> бит 1 (pwm_fwd_en)
    "kăraḍ": 2, "kăraḍăt": 2, # 3 -> бит 2 (pwm_rev_en)
    "əkkoẓ": 3, "əkkoẓăt": 3, # 4 -> бит 3 (hw_brake_en)
}

# 3. Отображение слов Тамашек в консонантные корни Тифинаг для чистых ASCII-идентификаторов VHDL
CONSONANT_ROOTS = {
    "əššəɣəl":   "SGL", # ŠƔL - Операционный (Operational)
    "oɣəl":      "QL",  # QL  - Ждать (Idle)
    "asikəl":    "SKL", # SKL - Двигаться (Moving)
    "əssəḍarət": "DRT", # ḌRT - Назад (Reverse)
    "amtəll":    "MTL", # MTL - Ошибка (Fault)
}

@dataclass
class BitAction:
    op: str      # "SET" (ad ăg) или "CLR" (ad əkkəs)
    vector: str  # "tihun"
    bit_idx: int # 0..3

@dataclass
class Transition:
    verb: str
    event_bit: int
    event_name: str
    target: str
    qualifier: Optional[str] = None

@dataclass
class StateNode:
    name: str
    root: str
    parent: str = "Hsm_Top"
    entry_act: Optional[BitAction] = None
    exit_act: Optional[BitAction] = None
    init_target: Optional[str] = None
    transitions: List[Transition] = field(default_factory=list)

@dataclass
class HsmModel:
    name: str = ""
    cnt_name: str = "cnt"
    cnt_init: str = "0"
    initial_super: str = ""
    states: Dict[str, StateNode] = field(default_factory=dict)

def parse_action(expr: str) -> BitAction:
    # Парсинг: ad ăg tihun əyyăn  |  ad əkkəs tihun əssin
    parts = expr.strip().split()
    if len(parts) != 4 or parts[0] != "ad":
        raise ValueError(f"Неверный формат действия: {expr}")
    op = "SET" if parts[1] == "ăg" else "CLR"
    vec_name = parts[2]
    bit_idx = TAMASHEQ_NUMERALS[parts[3]]
    return BitAction(op=op, vector=vec_name, bit_idx=bit_idx)

def parse_tamasheq_dsl(dsl_text: str) -> HsmModel:
    model = HsmModel()
    curr: Optional[StateNode] = None
    trans_re = re.compile(r"^(\S+)\s+a\s+(ad\s+\S+)\s+(\S+)(?:\s+(\S+))?$")

    for raw in dsl_text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue

        if line.startswith("Amănokal n-"):
            model.name = line.split("n-")[1].rstrip(":")
        elif line.startswith("ila "):
            _, c_var, _, c_val = line[4:].split()
            model.cnt_name, model.cnt_init = c_var, c_val
        elif line.startswith("dăy "):
            parent, st_name = [x.strip() for x in line[4:].rstrip(":").split("->")]
            root = CONSONANT_ROOTS.get(st_name, st_name.upper())
            curr = StateNode(name=st_name, root=root, parent=parent)
            model.states[st_name] = curr
        elif line.startswith("izzar ad iggəš "):
            tgt = line.replace("izzar ad iggəš ", "").strip()
            if curr is None:
                model.initial_super = tgt
            else:
                curr.init_target = tgt
        elif line.startswith("ugəš ehăn"):
            curr.entry_act = parse_action(line.split("->")[1])
        elif line.startswith("azəgar dăy ăhăn"):
            curr.exit_act = parse_action(line.split("->")[1])
        else:
            m = trans_re.match(line)
            if m and curr:
                src, verb, tgt, qual = m.groups()
                bit, ev_name = VERB_TO_EVENT_BIT[verb]
                curr.transitions.append(Transition(verb, bit, ev_name, tgt, qual))

    return model

def compute_leaf_outputs(model: HsmModel, leaf: StateNode) -> str:
    # Вычисляет 4-битный вектор outputs_vec на основе иерархии (предок + лист)
    bits = ['0', '0', '0', '0']
    chain = []
    node = leaf
    while node and node.name != "Hsm_Top":
        chain.append(node)
        node = model.states.get(node.parent)
    for st in reversed(chain):
        if st.entry_act and st.entry_act.op == "SET":
            bits[3 - st.entry_act.bit_idx] = '1'
    return "".join(bits)

def generate_compact_vhdl(model: HsmModel) -> str:
    # Определяем листовые состояния (те, у которых нет дочерних)
    parents = {st.parent for st in model.states.values()}
    leaves = [st for st in model.states.values() if st.name not in parents]
    leaf_enum = ", ".join(f"ST_{st.root}" for st in leaves)

    # Начальное листовое состояние через цепочку izzar ad iggəš
    init_node = model.states[model.initial_super]
    while init_node.init_target:
        init_node = model.states[init_node.init_target]
    init_vec = compute_leaf_outputs(model, init_node)

    # Суперсостояние Operational (əššəɣəl) и его централизованные перехваты
    super_st = model.states[model.initial_super]
    fault_tr = super_st.transitions
    fault_cond = " or ".join(f"events_vec({t.event_bit}) = '1'" for t in fault_tr)
    fault_leaf = model.states[fault_tr[0].target]
    fault_vec = compute_leaf_outputs(model, fault_leaf)
    inc_cnt = " cnt  '0'); outputs_vec <= \"{init_vec}\"; -- izzar -> {init_node.name}",
        f"            elsif st /= ST_{fault_leaf.root} and ({fault_cond}) then -- dăy {super_st.name}: перехват аварии",
        f"                st <= ST_{fault_leaf.root};{inc_cnt} outputs_vec <= \"{fault_vec}\"; -- azəgar dăy ăhăn {super_st.name}",
        "            else",
        "                case st is"
    ]

    for lf in leaves:
        branches = []
        for idx, tr in enumerate(lf.transitions):
            tgt_st = model.states[tr.target]
            while tgt_st.init_target:
                tgt_st = model.states[tgt_st.init_target]
            out_vec = compute_leaf_outputs(model, tgt_st)
            kw = "if" if idx == 0 else "elsif"
            branches.append(
                f"{kw} events_vec({tr.event_bit}) = '1' then st <= ST_{tgt_st.root}; outputs_vec <= \"{out_vec}\"; -- {tr.verb}"
            )
        body = " ".join(branches) + " end if;"
        lines.append(f"                    when ST_{lf.root:<3} => {body}")

    lines.extend([
        "                end case;",
        "            end if;",
        "        end if;",
        "    end process;",
        "    -- psl default clock is rising_edge(clk);",
        "    -- psl assert always not (outputs_vec(1) = '1' and outputs_vec(2) = '1');",
        f"    -- psl assert always (st = ST_{fault_leaf.root}) -> (outputs_vec = \"{fault_vec}\");",
        "end architecture;"
    ])
    return "\n".join(lines)

if __name__ == "__main__":
    poetic_tam = """
    Amănokal n-DriveController:
        ila uint32_t faultCount = 0
        izzar ad iggəš əššəɣəl

        dăy Hsm_Top -> əššəɣəl:
            ugəš ehăn        -> ad ăg tihun əyyăn
            azəgar dăy ăhăn  -> ad əkkəs tihun əyyăn
            izzar ad iggəš oɣəl

            əššəɣəl a ad ăyšəd amtəll ăggên
            əššəɣəl a ad ərkən amtəll ăggên

            dăy əššəɣəl -> oɣəl:
                oɣəl a ad ăhwəy asikəl
                oɣəl a ad ăqqəl əssəḍarət

            dăy əššəɣəl -> asikəl:
                ugəš ehăn        -> ad ăg tihun əssin
                azəgar dăy ăhăn  -> ad əkkəs tihun əssin
                asikəl a ad əbdəd oɣəl

            dăy əššəɣəl -> əssəḍarət:
                ugəš ehăn        -> ad ăg tihun kăraḍ
                azəgar dăy ăhăn  -> ad əkkəs tihun kăraḍ
                əssəḍarət a ad əbdəd oɣəl

        dăy Hsm_Top -> amtəll:
            ugəš ehăn        -> ad ăg tihun əkkoẓ
            amtəll a ad əkən əššəɣəl
    """
    ast = parse_tamasheq_dsl(poetic_tam)
    print(generate_compact_vhdl(ast))
