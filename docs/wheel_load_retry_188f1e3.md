# Retry after incomplete producer frame

Run 48765618507 at 188f1e3: both fixed and wishbone jobs built successfully, but failed at `contacts()` with `AssertionError: incomplete final producer frame`. The producer buffered output between 100-step flushes; pausing the simulation does not guarantee that its stream ends on a complete record. This is a likely buffering cause, not confirmed physical failure or a valid load result. Preserve the failed artifacts.

For wheel-load jobs only, enable a flush after every complete physics step; flush complete wheel geometry samples. Require the final END_STEP, verify file hashes are stable after pause, and require exact consecutive coverage of both geometry measurement windows. No partial frame removal, relaxed assertions, dynamics or criteria changes. Stage1 default producer flush policy stays unchanged. New runtime evidence required.
