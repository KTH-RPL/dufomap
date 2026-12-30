"""Compare the scores printed by evaluate_all.py with the published ones."""
import re
import sys

TOLERANCE = 1.0  # percentage points, for each of SA, DA and AA

# Paper, Table I, rows "DUFOMap (Ours)" and "DUFOMap* (Ours)"; 05 is from the
# project page of the authors, which has no online row for it.
PUBLISHED = {
    "offline": {
        "00": (97.96, 98.72, 98.34),
        "av2": (96.67, 88.90, 92.70),
        "semindoor": (99.64, 83.00, 90.94),
        "05": (97.08, 96.77, 96.92),
    },
    "online": {
        "00": (98.37, 92.37, 95.31),
        "av2": (98.66, 73.98, 85.43),
        "semindoor": (99.94, 54.76, 73.98),
    },
}


def read_scores(path):
    """Return {sequence: (SA, DA, AA)} from the text of evaluate_all.py."""
    scores = {}
    seq = None
    with open(path, encoding="utf-8") as stream:
        for line in stream:
            line = re.sub(r"\x1b\[[0-9;]*m", "", line)
            if line.startswith("Evaluation results in seq"):
                seq = line.split()[-1]
            elif line.startswith("| dufomap"):
                cells = [c.strip() for c in line.strip().strip("|").split("|")]
                scores[seq] = tuple(float(c) for c in cells[3:6])
    return scores


def main():
    scores = read_scores(sys.argv[1])
    published = PUBLISHED[sys.argv[2]]
    compared = 0
    passed = True
    for seq, ours in scores.items():
        paper = published.get(seq)
        if paper is None:
            print(f"[demo] {seq}: SA {ours[0]:.2f} DA {ours[1]:.2f} AA {ours[2]:.2f} | not published")
            continue
        compared += 1
        good = all(abs(a - b) <= TOLERANCE for a, b in zip(ours, paper))
        passed = passed and good
        print(
            f"[demo] {seq}: SA {ours[0]:.2f} DA {ours[1]:.2f} AA {ours[2]:.2f}"
            f" | published {paper[0]:.2f} {paper[1]:.2f} {paper[2]:.2f}"
            f" | {'within' if good else 'NOT within'} {TOLERANCE} point"
        )
    passed = passed and compared > 0
    print(f"[demo] RESULT: {'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
