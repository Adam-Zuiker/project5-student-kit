# Project 5 starter directories

This folder contains **four alternatives**, not one submission. Choose one: `python/`, `c/`,
`cpp/`, or `rust/`. Read `docs/PROJECT5_MOTION_PLANNING.md` first; it is the full assignment.

Each starter builds and runs as-is, but it does nothing useful yet. It gives you:

| Language | Where to start | Course-supplied XML parser (the same one as Project 3) |
|---|---|---|
| Python | `src/main.py`; `src/urdf_example.py` shows the XML plumbing | the standard library's `xml.etree.ElementTree` |
| C | `src/main.c`; `src/urdf_example.c` shows the XML plumbing | ezxml 0.8.6 in `third_party/ezxml/` (built by the `Makefile`) |
| C++ | `src/main.cpp`; `src/urdf_example.cpp` shows the XML plumbing | pugixml 1.14 in `third_party/pugixml/` |
| Rust | `src/main.rs` (`print_links` shows the XML plumbing) | roxmltree 0.20.0 in `vendor/roxmltree/` (a path dependency in `Cargo.toml`) |

The examples only read XML. The vendored parsers are unmodified upstream releases; their
licenses are next to their sources. You MAY replace them with your own parser, or reuse the
URDF reader you wrote for Projects 3 and 4.

What the starters do **not** include is your middleware, your parameter server, or any node.
Bring your Project 1 rosbridge gateway and publish/subscribe layer and your Project 3/4 parameter
server, URDF reader and forward kinematics, and write what `spec/MOTION_API.md` describes: the
2-D planner `/plan_path_2d` (which needs no robot description), then your collision checker and
the configuration-space planner `/plan_motion`. Extend the `Makefile` so
that `make build` compiles everything and `make run` starts the graded runtime (gateway on
`127.0.0.1:9095` plus whatever provides those interfaces). How you split this into files,
classes, and processes is up to you. Three reminders from the handout: your gateway and every
node-to-node connection must accept lines of at least 1 MiB; your gateway's service-call
timeout must be at least 30 seconds, longer than your slowest plan; and nothing in `make run` may
publish `/joint_states` or set `robot_description`.

**Rust and `serde_json`.** The course environment builds Rust offline from a fixed set of crates.
To use `serde_json`, add this line under `[dependencies]` in `Cargo.toml`:

```toml
serde_json = { version = "=1.0.151", features = ["float_roundtrip"] }
```

The set is `serde_json` 1.0.151 and the crates it needs: `serde`, `serde_core` and `serde_derive`
1.0.229, `itoa` 1.0.18, `memchr` 2.8.3, `zmij` 1.0.23, `proc-macro2` 1.0.107, `quote` 1.0.47,
`syn` 3.0.3 and `unicode-ident` 1.0.24. If you submit a `Cargo.lock`, it must list exactly these
versions: one that `cargo` wrote with network access may name newer ones, which do not resolve
offline. No other crate is available.

To submit, create `submission.tar.gz` from the **contents** of the one directory you chose, so
its `Makefile` is at the archive root. From the student kit's root, `./make_submission.sh
<python|c|cpp|rust>` does this for you. Do not submit this parent `starter/` directory.
