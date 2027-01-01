# Diagnose a Hub session over HTTP MCP

Keep the desktop open and go to **Settings → Agent & MCP**. Use **Copy URL** for the Streamable HTTP endpoint, normally `http://127.0.0.1:8721/mcp`. Create a separate key for each client. **Copy read key** permits inspection. **Copy test key** also permits edits and simulations across projects. Creating a key approves the client once.

In T3, set the Ozton MCP server URL and add the `Authorization` header. Paste the complete copied value, including its `Bearer ` prefix, into the private header field. Save and reconnect. Keep the value out of chat, source control and logs. Hub stores only a digest and displays a client ID for each key.

A reconnect or desktop restart reuses the key. The desktop owns running jobs, so a client disconnect leaves them running. **Revoke** blocks the key on existing sessions and future connections. To stop a running job, cancel it separately. Review client activity in **Output** or with `output_history {"source":"mcp"}`.

Read-only access is enough for the diagnostic steps below. Successful calls expose the same JSON through `structuredContent` and the text response.

Start with **`recent_activity {}`**. This reads the Hub snapshot, the active session’s latest events, simulation job summaries and the last five minutes of Output. It never builds or reruns the robot.

| Question | Tool and arguments |
| --- | --- |
| Which sources are connected and recording? | `workspace_state {}` |
| What failed in Hub? | `recent_activity {"lookback_s":900,"limit":5}` |
| What did the build report? | `output_history {"process":"hub","source":"build+upload","level":"ERROR"}` |
| Which seeds failed? | `sim_job_results {"job_id":"<id>","verdict":"failed"}` |
| What happened just before the stop? | `events {"job_id":"<id>","run_id":3,"newest_first":true,"limit":12}` |
| Which channels changed around that event? | `telemetry_window {"job_id":"<id>","run_id":3,"contains":"motor","start_s":2,"end_s":4}` |
| Where is a replay after the job leaves history? | `runs {"source":"simulation","route":"Blue Tower","include_batches":true,"limit":5}` |

Use the returned `run_id` from the trial, even when the job finished out of order. A completed trial without a verdict is **ungraded**. A trial without a saved log still has an outcome, but its telemetry is unavailable.

For `inspect`, `events`, `channels`, `query`, `series` and `telemetry_window`, omit the recording selector for the active Hub session. To examine another recording, pass its `log` path or a `job_id` and `run_id` pair. Session indices start at zero. Filter `telemetry_window` by channel name and set `samples` to zero for statistics alone. Use `series` for exact points or `query` for decoded records. Samples retain their original times across gaps.

Output spans the whole process and uses Unix milliseconds. Session times use elapsed seconds. Follow `next_cursor` with the same Output filters, including on empty pages. Other paged tools return `next_offset`.
