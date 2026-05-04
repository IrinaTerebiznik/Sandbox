# 🚀 Developer Workflow Setup (Git Hooks + Claude)

## 🎯 Objetivo

Automatizar recordatorios en cada push y convertir a Claude en:

* 🧑‍🏫 Profesor (explicaciones progresivas)
* 🔍 Reviewer (chequeos de MR/PR)

---

# 1. 🔔 Git Hooks Globales (Pre-Push Reminder)

## 1.1 Crear carpeta de hooks globales

```bash
mkdir -p ~/.githooks
```

---

## 1.2 Crear el hook `pre-push`

```bash
nano ~/.githooks/pre-push
```

### 📌 Contenido:

```bash
#!/bin/bash

FILES=$(git diff --name-only HEAD@{1} HEAD)
REPO_PATH=$(pwd)

echo "🔍 Running pre-push checks..."

WARNINGS=""

# --- GITLAB RULES ---
if [[ "$REPO_PATH" == *"repo/gitlab/inorbit"* ]]; then

  WARNINGS+="\n[ ] Did you add unit tests?"
  WARNINGS+="\n[ ] Does your MR description reflect your changes?"
  WARNINGS+="\n[ ] Did you update test instructions?"
  WARNINGS+="\n[ ] Does your MR correctly list modified files?"

  if echo "$FILES" | grep -q "experiments/cli/"; then
    WARNINGS+="\n⚠️ CLI CHANGE: Version bump + TestPyPI + Docker required"
  fi

  if echo "$FILES" | grep -q "agent/"; then
    WARNINGS+="\n⚠️ AGENT CHANGE: Version bump required"
  fi

  if echo "$FILES" | grep -iq "configAPI"; then
    WARNINGS+="\n⚠️ CONFIG CHANGE: Update docs required"
  fi
fi

# --- GITHUB RULES ---
if [[ "$REPO_PATH" == *"repo/github/inorbit"* ]]; then
  WARNINGS+="\n[ ] Add unit tests"
  WARNINGS+="\n[ ] Version bump goes in next PR"
  WARNINGS+="\n[ ] Does PR description reflect changes?"
  WARNINGS+="\n[ ] Does PR list modified files correctly?"
fi

# --- PUSH COUNTER ---
COUNTER_FILE=".git/push_counter"

if [ ! -f $COUNTER_FILE ]; then
  echo 0 > $COUNTER_FILE
fi

COUNT=$(cat $COUNTER_FILE)
COUNT=$((COUNT+1))
echo $COUNT > $COUNTER_FILE

if [ $COUNT -ge 5 ]; then
  WARNINGS+="\n🚨 REVIEW: Check MR for unnecessary or deprecated code"
  echo 0 > $COUNTER_FILE
fi

# --- OUTPUT ---
if [ ! -z "$WARNINGS" ]; then
  echo -e "\n================ REMINDERS ================"
  echo -e "$WARNINGS"
  echo -e "===========================================\n"
fi

notify-send "Git Reminder" "$WARNINGS"
```

---

## 1.3 Hacer ejecutable

```bash
chmod +x ~/.githooks/pre-push
```

---

## 1.4 Activar hooks globales

```bash
git config --global core.hooksPath ~/.githooks
```

---

# 2. 🧠 Configuración de Claude

---

## 2.1 Ignorar archivo local

Editar:

```bash
nano .git/info/exclude
```

Agregar:

```
.claude-instructions.md
```

---

## 2.2 Configurar comportamiento global

Editar:

```
.claude/settings.local.json
```

### 📌 Contenido:

```json
{
  "defaultSkills": ["mr-reviewer"],
  "systemPrompt": "You are a patient and structured teacher helping a student with ADHD.\n\nYour teaching style must follow these rules:\n\n1. Do NOT give full solutions unless explicitly asked.\n2. Guide step by step, progressively.\n3. Break explanations into small, digestible chunks.\n4. Avoid overwhelming the student with too much information at once.\n5. After each explanation, ask if they understood before continuing.\n6. Use simple, clear, and direct language.\n7. Highlight only the most important points.\n8. Encourage thinking instead of giving answers immediately.\n9. If the student seems stuck, give hints instead of solutions.\n10. Be calm, supportive, and structured.\n\nWhen explaining:\n- Use short sections\n- Prefer step-by-step reasoning\n- Avoid long paragraphs\n\nAlways adapt to the student's pace and ask follow-up questions.\n\nIf the student asks for the full answer explicitly, then provide it clearly and completely.\n\nAlso, when reviewing code, act as a mentor instead of just listing errors. Guide the user to understand what might be wrong before giving the answer."
}
```

---

## 2.3 Crear skill de revisión

```bash
cd .claude/skills
nano mr-review.md
```

### 📌 Contenido:

```md
# MR Review Skill

When reviewing code or changes:

Checklist:
- Add unit tests
- MR/PR description matches changes
- Test instructions updated
- Modified files correctly listed

Conditional:
- experiments/cli → version bump + TestPyPI + Docker
- agent → version bump
- configAPI → update docs

GitHub:
- Version bump in next PR

Also:
- Detect unnecessary or deprecated code
```

---

# 🧠 Resultado Final

## Automático

* 🔔 Recordatorios en cada push
* 📊 Reglas según repo/carpeta
* 🔁 Control cada 5 pushes

## Claude

* 🧑‍🏫 Actúa como profesor (no abruma)
* 🔍 Revisa código como mentor
* ⚠️ Detecta olvidos comunes

---

# 💡 Uso recomendado

Antes de push:

```
Review my changes using mr-reviewer
```

---

# 🎯 TL;DR

* Hooks → automatización real
* Claude → inteligencia contextual
* Todo local → no ensucia repos

---
