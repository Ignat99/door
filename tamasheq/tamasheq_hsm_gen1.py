def parse_tamasheq_dsl(dsl_text: str) -> HsmModel:
    model = HsmModel()
    curr: Optional[StateNode] = None
    trans_re = re.compile(r"^(\S+)\s+a\s+(ad\s+\S+)\s+(\S+)(?:\s+(\S+))?$")
    nest_re  = re.compile(r"^dăy\s+(\S+)\s+n-(\S+):$")
    act_re   = re.compile(r"^făl\s+(ugəš ehăn|azəgar dăy ăhăn),\s+(ad\s+.+)$")

    for raw in dsl_text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue

        if line.startswith("Amănokal n-"):
            model.name = line.split("n-")[1].rstrip(":")
        elif line.startswith("wăr ila "):
            # wăr ila əmtəll -> автоматический 32-битный счётчик в 0
            model.cnt_name = "cnt_" + CONSONANT_ROOTS.get(line[8:].strip(), "ERR").lower()
            model.cnt_init = "0"
        elif m := nest_re.match(line):
            # dăy ăfălla n-əššəɣəl:  |  dăy əššəɣəl n-oɣəl:
            parent_raw, st_name = m.groups()
            parent = "Afălla" if parent_raw in ("ăfălla", "afălla") else parent_raw
            root = CONSONANT_ROOTS.get(st_name, st_name.upper())
            curr = StateNode(name=st_name, root=root, parent=parent)
            model.states[st_name] = curr
        elif line.startswith("izzar ad iggəš "):
            tgt = line.replace("izzar ad iggəš ", "").strip()
            if curr is None:
                model.initial_super = tgt
            else:
                curr.init_target = tgt
        elif m := act_re.match(line):
            # făl ugəš ehăn, ad ăg tihun əyyăn
            trigger, action_str = m.groups()
            if trigger == "ugəš ehăn":
                curr.entry_act = parse_action(action_str)
            else:
                curr.exit_act = parse_action(action_str)
        elif m := trans_re.match(line):
            src, verb, tgt, qual = m.groups()
            bit, ev_name = VERB_TO_EVENT_BIT[verb]
            curr.transitions.append(Transition(verb, bit, ev_name, tgt, qual))

    return model
