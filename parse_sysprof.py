import sys

total_samples = 0
processes = []
current_symbol = None
current_total = 0
depth = 0

for line in sys.stdin:
    stripped = line.strip()
    if not stripped:
        continue

    # Record total system samples from "All Processes" node
    if "total:" in stripped:
        try:
            val = int(stripped.split("total:", 1)[1].strip().rstrip(","))
            if depth == 3 and total_samples == 0:
                total_samples = val
            elif depth == 4:
                current_total = val
        except ValueError:
            pass

    # Record process name at depth 4
    if "symbol:" in stripped and depth == 4:
        sym = stripped.split("symbol:", 1)[1].strip().rstrip(",")
        current_symbol = sym.strip("\"' ")

    # Maintain structural depth
    opens = stripped.count("{")
    closes = stripped.count("}")

    if opens > 0:
        depth += opens
    if closes > 0:
        for _ in range(closes):
            if depth == 4 and current_symbol:
                processes.append((current_total, current_symbol))
                current_symbol = None
                current_total = 0
            depth -= 1

processes.sort(key=lambda x: x[0], reverse=True)

print("Total Samples Recorded: %d\n" % total_samples)
print("%-10s %-9s %s" % ("Samples", "% Total", "Process / Command"))
print("-" * 75)
for tot, sym in processes[:25]:
    pct = (tot / total_samples * 100) if total_samples else 0.0
    short_sym = sym if len(sym) <= 75 else sym[:72] + "..."
    print("%-10d %-8.2f%% %s" % (tot, pct, short_sym))
