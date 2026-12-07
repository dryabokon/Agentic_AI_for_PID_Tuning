"""The operator console's Mission: each line of the operator and what came of it, as one card.

    the line  ->  how the agent read it (what it said with its calls)  ->  the tools it called  ->  the plan's steps
              ->  how each was flown  ->  what the agent answered

A card is built of what the console and the agent already keep (the command records and a plan's steps,
utils_console.py; the agent's turns, utils_console_agent.py): nothing is decided here. It is for whoever wants to see
that the line became these calls of the catalog, that each step was this call, and how it was flown: a step that went
as asked is one row, a step that did not (refused, stopped, replaced, failed, ended short of its goal) says why.
A command given by the page's controls or a terminal is a card too, without an agent's part.

Standard library only (src/tests/test_console_mission.py).
"""
import utils_console

CARDS = 40               # the last cards given to the page
ODD = ("refused", "stopped", "replaced", "failed", "ended", "not sent")      # not flown as it was asked


def took(item):
    """Seconds from a command's (a step's) start to its end, or None while it has none."""
    return None if item.get("t") is None or item.get("t_end") is None else round(item["t_end"] - item["t"], 1)


def call(name, params, record, blocked=None):
    """One call of the catalog and what came of it: a plan's steps as rows, any other command as one row."""
    fn = utils_console.Console._words(name, params if isinstance(params, dict) else {})
    kind = utils_console.COMMANDS[name][1] if name in utils_console.COMMANDS else None      # flight / now / set
    if record is None:                                   # STOP came while the agent was answering
        return {"fn": fn, "tool": name, "kind": kind, "state": "not sent", "why": blocked, "steps": [], "t_end": None}
    state, steps = record["state"], []
    for step in record.get("plan", []):
        steps.append({"n": step["n"], "fn": utils_console.Console._words(step["name"], step["params"]),
                      "text": step["says"], "lap": step["lap"], "state": step["state"], "took": took(step),
                      "metres": step["metres"], "odd": step["state"] in ODD, "note": step["note"]})
    if "plan" not in record and state != "refused":      # a refused call has no flight: its reason is the call's why
        steps.append({"n": None, "fn": fn, "text": record.get("says"), "lap": None, "state": state,
                      "took": took(record), "metres": record.get("metres"), "odd": state in ODD,
                      "note": record["result"] if state in ODD else None})
    why = None
    if state == "refused":
        why = record["result"] or record["text"]         # at its start (result), or when it was sent (text)
    elif state in ODD:
        why = record["result"] or next((s["note"] for s in steps if s["odd"] and s["note"]), None)
        cut = next((s for s in steps if s["odd"] and s["n"]), None)
        if cut and state in ("stopped", "replaced"):     # where the plan was cut
            why = f"at step {cut['n']} of {len(steps)}"
    if state != "refused":                               # as the console read it (a refused record's text is its reason)
        fn = record["text"].replace(" after what is flown", "")
    return {"fn": fn, "tool": name, "kind": kind, "state": state,
            "why": why, "steps": steps, "t_end": record["t_end"]}


def outcome(card):
    """The card's state and its last line: what is read first."""
    calls, answer = card["calls"], card["answer"]
    if answer and answer["seconds"] is None and not calls:
        return "answering", "the agent is answering"
    if not calls:
        return "answered", "answered in words: nothing was sent to the drone"
    for c in calls:
        if c["state"] == "running":
            now = next((s for s in c["steps"] if s["state"] == "running" and s["n"]), None)
            return "running", f"running: step {now['n']} of {len(c['steps'])}" if now else "running: " + c["fn"]
    if any(c["state"] == "waiting" for c in calls):
        return "running", "waiting for its turn"
    # a call the rules refused with another sent after it: the agent was told why and sent what is allowed
    mended = [c for i, c in enumerate(calls) if c["state"] == "refused"
              and any(later["state"] not in ("refused", "not sent") for later in calls[i + 1:])]
    calls = [c for c in calls if c not in mended]
    first = f"; {len(mended)} call{'s' * (len(mended) > 1)} refused by the rules first, then put right" if mended else ""
    bad = [c for c in calls if c["state"] in ODD]
    ended = max((c["t_end"] for c in calls if c["t_end"] is not None), default=None)
    seconds = "" if ended is None else f" in {max(ended - card['t'], 0):.0f} s"
    if not bad:
        return "done", f"done{seconds}{first}"
    worst = next((c for c in bad if c["state"] == "stopped"), bad[0])
    state = worst["state"] if len(bad) == len(calls) or worst["state"] == "stopped" else "partly"
    return state, f"{worst['fn']} {worst['state']}" + (f": {worst['why']}" if worst["why"] else "") + (
        f"; {len(calls) - len(bad)} of {len(calls)} calls done" if len(calls) > 1 else "")


def cards(console, agent=None):
    """What GET /api/console/mission answers. Reading it changes nothing."""
    turns = agent.turns_all() if agent is not None else []      # before the console's lock: the agent takes its own first
    with console.lock:
        records, out, asked = console.records, [], set()
        for turn in turns:
            card = {"key": f"t{turn['id']}", "order": turn["order"], "t": turn["t"], "who": "agent", "said": turn["text"], "title": None,
                    "reads": sum(1 for tool in turn["tools"] if tool.get("read")), "calls": [],
                    "read_tools": [tool["name"] for tool in turn["tools"] if tool.get("read")],
                    # what the agent said with its calls (how it read the line, why these tools), and what it answered
                    "reason": list(turn["why"]),
                    "answer": {"seconds": turn["seconds"], "words": [w for w in turn["said"] if w not in turn["why"]],
                               "model_calls": len(turn["calls"]),
                               "model_seconds": round(sum(c["seconds"] for c in turn["calls"]), 1)}}
            for tool in turn["tools"]:
                if tool.get("read"):
                    continue
                record = records[tool["record"]] if tool["record"] is not None else None
                asked.add(tool["record"])
                card["calls"].append(call(tool["name"], tool["params"], record, tool.get("blocked")))
            out.append(card)
        for record in records:                           # what nobody's line asked for: the controls, a terminal
            if record["id"] not in asked:
                out.append({"key": f"c{record['id']}", "order": record["order"], "t": record["t"],
                            "who": record["author"], "said": None,
                            "title": record.get("by_rule") or      # what a rule fired: the rule is its line
                                     {"operator": "by the controls", "cli": "from a terminal",
                                      "system": "the console itself"}.get(record["author"], record["author"]),
                            "reads": 0, "read_tools": [], "reason": [], "answer": None,
                            "calls": [call(record["name"], record["params"], record)]})
        out.sort(key=lambda card: card["order"])
        for card in out:
            card["state"], card["outcome"] = outcome(card)
        return {"schema_version": 1, "seconds": console.seconds(), "cards": out[-CARDS:]}
