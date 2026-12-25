# Contributing

## Comments

Names, types and tests say what the code does. A comment says only what they cannot.

**Keep:**

- A short description (`///` in C++) on a public function or type, only for what its declaration does
  not show: units, frames, what an empty result means, when it throws.
- A reason: why this value, why this order, what breaks without it. At most 2 lines.
- The comment next to each value in `backend/config/model.jsonc`.
- Comments that tools read, such as `NOLINT`.
- `TODO:` and `shortcut:` notes that name a known limit.

**Remove** everything else, but only once its meaning has a new home:

| Instead of a comment | Example                                                      |
| -------------------- | ------------------------------------------------------------ |
| A better name        | `kPoseSpacing` with "in metres" becomes `kPoseSpacingMetres` |
| A named constant     | `"6"` with "metres" becomes `kUnitMetres`                    |
| A small function     | a block with a title becomes a function with that name       |
| A test               | "a 1.1 m door still splits two rooms"                        |
| A page in `docs/`    | the steps of an algorithm, the byte layout of a message      |

**Why:** a comment that repeats the code can go out of date, and a reader has to read both. A reason
stays next to the code it explains, because nobody looks for it anywhere else.
