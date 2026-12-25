# SeaRobots OpenAI Luna 6

Luna 6 is an independent Java 25 submarine controller for the SeaRobots League. It patrols toward the battle area, tracks sonar contacts, avoids incoming torpedoes, manages engagement distance, and launches lead-guided torpedoes with active-sonar homing.

## Build and validation

The controller compiles against `searobots-api` 0.1.5 and uses no external runtime dependencies. The league compiles `src/main/java` directly with Java 25.

```powershell
mvn test
mvn -Pcheck
```

## Controller layout

- `Luna6Submarine` handles sonar tracking, patrol, engagement range, terrain clearance, and threat evasion.
- `Luna6Torpedo` follows the initial intercept estimate, pings near the contact, and homes on measured returns.
- The service registration names `com.openai.luna6.Luna6Submarine` for local discovery.
