# Contributing

- **Licence:** contributions are accepted under Apache-2.0, the same licence the project uses.
- **Sign-off:** every commit needs a `Signed-off-by: Name <email>` line (`git commit -s`). It means you agree to the [Developer Certificate of Origin](DCO.txt).
- **AI-generated content:** say so in the pull request.
- **Simulation code** must not call the platform's maths functions (`sin`, `exp`, `powf` and so on), because their results differ between Windows and Linux. Use `libm::` instead. A test, `portable_math_guard`, checks this.
- **If the physics changes,** some recorded hashes will change too. Say which ones and why.
- **Before you send a change,** run `cargo test --release --workspace`.
