"""Count first-plan skill outcomes per object and recovery by later layouts."""
import fileinput
import json
from collections import Counter


def counts(rows):
    passed, total = Counter(), Counter()

    def record(name, success):
        total[name] += 1
        passed[name] += int(success)

    for row in rows:
        attempts = row.get("planning_attempts")
        if not attempts or "skills" not in attempts[0]:
            continue
        first = attempts[0]
        seen = set()
        for event in first["skills"]:
            skill = event["skill"]
            target = event.get("target", "")
            if (skill, target) in seen:
                continue
            seen.add((skill, target))
            record(f"{skill}_{target.split('_')[0]}" if target else skill, event["success"])
            if skill == "preview":
                record("grouped", event["grouped"])
                record("collision_free", not event["bag_collisions"])
        record("first_plan", first["accepted"])
        if not first["accepted"]:
            record("recovered", row["success"])
        record("episode", row["success"])
    return {k: (passed[k], total[k]) for k in sorted(total)}


if __name__ == "__main__":
    results = counts(json.loads(line) for line in fileinput.input())
    if not results:
        raise SystemExit("No recorded skills. Use attempts.jsonl from a replanned packing run.")
    for name, (success, total) in results.items():
        print(f"{name:20} {success}/{total} ({success/total:.1%})")
