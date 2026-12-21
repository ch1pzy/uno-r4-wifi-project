trigger: always_on


Documentation & Context Maintenance Rules

Every code modification must leave the codebase easier to understand, maintain, and navigate for both human developers and future AI agents. Treat project documentation and .agent/ files as living parts of the implementation—a task is not complete until both the code and its surrounding context are updated.

1. Inline Code Documentation

• Public Interfaces & APIs: Every new or modified function, method, class, struct, enum, or module must have complete docstrings (e.g., Doxygen, JSDoc, Python docstrings) explaining:
	• Purpose: What the unit does and why it exists.
	• Parameters & Returns: Expected types, units, valid ranges, and edge-case behaviors (e.g., nullptr, empty collections, error codes).
	• Side Effects & State: Any hardware interactions, global state mutations, I/O operations, or thread-safety/concurrency constraints.
• Explain "Why", Not "What": Avoid redundant comments that merely restate obvious syntax. Document architectural intent, non-obvious workarounds, hardware quirks, timing constraints, and magic numbers.
• Refactor Cleanup: When modifying or deleting code, immediately update or remove stale comments and docstrings in the same commit/turn so documentation never drifts from actual behavior.

2. Project Definition & Architecture Files

Whenever you add a new feature, alter system architecture, change build configurations, or introduce new dependencies, inspect and update the relevant project reference files in the same task:
• Project Overview (README.md / ARCHITECTURE.md): Update setup steps, directory trees, module responsibilities, data flows, and configuration flags if a feature alters how the project is built, deployed, or structured.
• Environment & Build Configs: Document any newly introduced environment variables, build flags, hardware pinouts, or external service dependencies in their respective template or config files (e.g., .env.example, platformio.ini, docker-compose.yml).

3. Agent Rules & Memory Synchronization (.agent/)

Future agents rely on .agent/ files to investigate code safely without breaking established invariants. Before concluding a task involving a new feature or pattern, verify whether .agent/ needs updates:
• Domain & Coding Rules (.agent/rules/): If you establish a new architectural pattern, naming convention, library restriction, or hardware/API constraint, add or update the corresponding rule file so future agents follow it automatically.
• Workflows (.agent/workflows/): If a new feature introduces new build, test, deployment, or verification steps, update the relevant workflow file.
• Keep Rules Concise & Actionable: Write rules as clear imperatives ("Do X", "Never Y") rather than vague prose. Reference specific file paths, symbols, or modules so future agents can locate code quickly during investigation.

4. Pre-Completion Verification Checklist

Before marking any coding task complete, verify:
1. All new/modified symbols have accurate docstrings covering inputs, outputs, and side effects.
2. Obsolete comments from refactored code have been removed.
3. Project definition files (README.md, architecture docs, config templates) reflect any new features, dependencies, or structural changes.
4. .agent/rules/ or .agent/workflows/ have been updated if new patterns, constraints, or operational steps were introduced.