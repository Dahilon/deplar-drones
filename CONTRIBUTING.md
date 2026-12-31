# Contributing

Thank you for looking. The most useful things right now, in order:

1. **Find mistakes.** A wrong number, a part that cannot be assembled, a formula that does not hold. Open an issue.
2. **Build a small piece and measure it.** One printed pod, one wing section, one motor on a scale. Real measurements are worth more than any calculation here.
3. **Fix something on a "Known issues" list.**

## Making a change

```
git clone https://github.com/Dahilon/deplar-drones.git
cd deplar-drones
python3.12 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python run.py check
```

1. Make a branch and change one thing at a time.
2. If the change touches the CAD or a formula, rerun that design: `run.py study <design>`, and `run.py fly <design>` if you have the ArduPilot simulator.
3. Run `run.py docs`. It rewrites the number tables and the web pages from the results. Do not edit those by hand.
4. Run `run.py check`.
5. Open a pull request. Say what changed, why, and what got better **and worse**.

## House rules

- **Say where a number comes from.** Calculated, simulated, from a maker's data sheet, or measured. If measured: how, and on what.
- **Never write "tested" about something that was only simulated.**
- **Publish the bad results too.** A failed simulator flight stays in the table.
- Plain words. Many readers do not have English as their first language.
- No weapons, no dropping of harmful items, no guidance toward people or aircraft. See [SAFETY.md](SAFETY.md).
- No prices, private contacts or personal data in files.

By contributing you agree that your work is shared under the licences in [LICENSE.md](LICENSE.md), and you confirm it is yours to share. Sign your commits off with `git commit -s`.
