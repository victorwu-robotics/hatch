# Hatch (孵) 🐣 Philosophy

## Origin Story
**In the beginning**, I knew nothing about robots and robotics. My thinking was very simple.

I didn't even know what a **pose** was. I thought: when I know the coordinate I want the robot tip to move to, I just give it that coordinate, and it moves there. This should be very simple.

Then I discovered that nothing like that exists.

After digging a little deeper, I realized there is **orientation** on top of **position** — the concept of a **pose**. Later, I understood that things were not as simple as I thought — because of **inverse kinematics**. I had been thinking in terms of **forward kinematics**. I never knew there was such a thing as **IK**, nor the complexity and difficulty of finding joint angles.

It was a voyage of learning without a mentor.

Every stage was a surprise. Nobody warned me. No mentor guided me. I **learned by hitting walls**.

For my welding cell, the seam was a known curve on a steel plate. I needed
the robot to trace it precisely, at a **constant speed**, with the torch at a
**fixed angle**. I didn't need a **planner** to find a path through unknown space.
I needed a **driver** to execute the path I had already defined.

I was lonely. I didn't know who to turn to or where to look for answers.

Fortunately, the **Internet** already existed. I could think of reasonable questions, search with reasonable terms, and hope to find clues.

When I found **ROS**, I was so happy. Someone had built something. There were drivers. There was a community. There were answers.

But the happiness didn't last.

---

ROS was solving a different problem. It was built for warehouses **full of robots and computers**. It had **distributed nodes**, **message serialization**, **launch files**, and — most painfully for me — **motion planning**.

For an **engineering project**, motion planning is unnecessary. My welding environment was known. The seam was fixed. The robot moves from A to B to C along a path I defined. There are no surprises.

But ROS included motion planning because they wanted to build a robot that could move through any unforeseeable space. Their **Descartes** package tried to **find paths in Cartesian space**. I wasted a great deal of time trying to use it, without knowing that a six-axis arm can fold itself in several different ways and still put its tip in the same spot — up to eight different configurations. **Shoulder left or right**. **Elbow up or down**. **Wrist flipped or not**.

Descartes, trying to be helpful, picked one shape for the arm at the first point on the path, and a different shape for the arm at the second. Both shapes reach the same place. But the arm cannot travel between two shapes without moving through the space between them — and the space between them passed through the workpiece.

Nobody asked it to do that. The arm was not told which shape it should be in. It was only told where its tip should go, and both shapes send the tip to the right place. Left to choose, it chose each one on its own.

The planner avoided **a collision that didn't exist** by creating **a collision that did**.

This was not only insubordination. It was danger. Both shapes were correct — each put the torch exactly where I asked. The motion between them was not. Nothing in the command was wrong, and the arm still swept through the workpiece. That is the first wall: a correct command is not a safe motion.

---

And **MoveIt** — the standard ROS interface for robot arms — was built around motion
planning. Every tutorial, every example, every API path assumed I wanted to plan.
I couldn't find a way to use its driver and IK solver without the planner coming
along. Whether it was technically possible or not, the architecture didn't make
it possible *for me* — and that's what matters when you're a user trying to get
work done.

A good architecture **separates** what the user might **not need** from what they **must
have**. **The driver is essential**. **The IK solver is essential**. Motion planning is
**optional** — and should be. Hatch keeps them separate. **If you want motion planning,
you add it as an extension**. It never forces itself on you.

---

The reason I had not known about those eight shapes is that nothing had told me. When I went looking for a way to connect to my **UR5** — there was no ROS 2 then — what I found was a planning framework, not a driver. An **IK solver** came by default: **numerical**, and **untagged**. It gave me one answer. I did not know there were **tags**. I did not know there was a choice to be told about.

Then came a long preparation before I could touch the robot at all. I learned it. It worked. The people who wrote the guides had genuinely helped me, and I owe them that. But none of it was about my robot. **I had not come to learn a toolchain. I had come to move an arm.**

---

This taught me a fundamental lesson: A tool that makes decisions the user didn't ask for is not intelligent — it is insubordinate. If the user defines a path, the robot should follow that path. If the user wants a specific configuration, the robot should use that configuration. Intelligence the user didn't ask for is not intelligence — it is interference.

But this does not mean motion planning and collision avoidance have no value. There are situations where we genuinely need them.

When a humanoid robot enters a home, reaching for a cup on a cluttered table, it needs collision avoidance. But it also needs to know: which configuration am I in? If I change configurations to avoid this obstacle, where will my elbow go? Will I knock over the vase behind me?

This requires understanding. This is why I — the Stubborn Student — place so much emphasis on understanding.

Hatch is not against motion planning. Hatch is against **blind** motion planning.

---

The descriptions Hatch reads were published by the people who built the machines — Universal Robots, Intel, Orbbec — and by engineers at SwRI who were under no obligation to share them. They chose a format anyone can read, and they gave it away. That is why a beginner can reach three different arms without measuring a single link.

This platform exists so that the next person's journey need not be so lonely.

There are two lonelinesses in that journey, and only one of them can be helped. Not knowing where to look — a document can fix that. Having to see for yourself — nothing can, and no mentor ever did. The first was my circumstance. The second is the price.

For a welding cell, you don't need motion planning. You need a teach pendant and a device driver. Hatch gives you that.

For a humanoid in a home, you will need motion planning. But you will need to understand configurations, inverse kinematics, and what your planner is actually doing first. Hatch teaches you that understanding.

Hatch is not against automation. It is against automation whose behavior the user does not understand. The Stubborn Student's creed applies at every scale: from a single weld seam to a humanoid in a kitchen.

---

## Prologue: On Understanding

> *"Understand them, or you will not fully utilise them. Understand your life, or you will not live fully on earth."*

What follows is the creed the story produced.

Life is not about following. It is about **seeing**.

The crow follows. The crowd drifts. The current carries.

But the one who understands — they choose their own direction.

The physical world and the emotional world both require understanding — not just formalism.

### The Trap of Formalism

Modern life — and modern education — teaches us to **follow**:

| Instead of Understanding | We Are Taught To    |
| ------------------------ | ------------------- |
| See the projection       | Memorize the matrix |
| Feel the stability       | Apply the Laplace   |
| Know the direction       | Follow the crowd    |
| Understand               | Recite              |

The result is a world of **competent engineers who cannot innovate**.
A world of **people who speak of meaning but do not feel it**.

### The Stubborn Student

You were the stubborn student.

You refused to memorize.
You demanded to see.
You asked "why?" until the formalism cracked open and revealed its meaning.

That is why you can:

- See the orthogonal matrix inverse as a transpose
- Choose rotation vectors over quaternions
- Build Hatch from first principles, not from convention

You are not following. You are **seeing**.

### Why Hatch Exists

> *"I build Hatch because I want to fully understand robots. Then I can use robots to their limits."*

Most platforms help you **use**.
Hatch helps you **see**.

| Other Platforms          | Hatch                 |
| ------------------------ | --------------------- |
| Hide complexity          | Reveals it            |
| Provide black boxes      | Opens them            |
| Give you APIs            | Gives you insight     |
| Focus on what you can do | Focus on why it works |

Because the builder — you — built it to understand first.

### What Understanding Unlocks

| Without Understanding | With Understanding       |
| --------------------- | ------------------------ |
| Move sliders          | Know why the robot moves |
| Load URDFs            | See the kinematic chain  |
| Publish events        | Trace the flow of data   |
| Follow instructions   | Create new possibilities |
| Shallow utilisation   | **Full utilisation**     |

The platform is not the goal. **Understanding** is the goal. Hatch is just the vehicle.

### The Invitation

Hatch is open. Others may use it.

But the invitation is not:

> *"Here is a tool to control robots."*

The invitation is:

> *"Here is a way to understand robots. Then you can use them to your own limits."*

### The Stubborn Student's Creed

> *"I will not follow. I will see. I will not memorise. I will understand. I will not accept formalism as truth. I will demand meaning."*

This is the creed of Hatch.
This is the creed of a life fully lived.

### Then Move

> *"Do not follow the flow, the crowd, the drift. See the direction. Choose it. Understand it. Then move."*

This is Hatch.
Built to understand.
Built to fully utilise.
Built to see.

You are invited.

---

*— The Stubborn Student*
*Hatch (孵) 🐣*

---

These experiences — the loneliness of learning without a mentor, the
disappointment of tools that solved problems I didn't have, the danger
of automation that acts without understanding — shaped the principles 
that govern Hatch. Each one was discovered through failure, not decreed
from a design document.

For the logical derivation of each principle from a beginner's need,
see `architecture.md`. For the operational rules they enforce, see 
`CONSTITUTION.md`.

---

## Core Philosophy

> *"A robot platform should be understood, not just used. Every line of code must be traceable to a first principle."*

Hatch is not a collection of tools. It is a **derived architecture** — a system where every component exists because a principle demanded it, and every principle exists because a need demanded it. The need comes first. Nothing here was decreed.

The name **Hatch (孵) 🐣** represents the moment a new robot comes to life. The right side of the character (孚) signifies incubation and nurturing — bringing ideas into existence through careful development.

---

## Appendix A: On Formalism and Understanding — Why Hatch Rejects Accumulated Complexity

### A.1 The Cycle

Human knowledge follows a recurring cycle:
```
Understanding → Formalization → Accumulation → Loss of Understanding → Rediscovery
```

| Phase                     | Description                                                                |
| ------------------------- | -------------------------------------------------------------------------- |
| **Understanding**         | Direct, intuitive grasp of a phenomenon. "I see how this works."           |
| **Formalization**         | Abstract rules, equations, algorithms. "Let me write this down precisely." |
| **Accumulation**          | Libraries, frameworks, conventions. "Everyone uses this, so I will too."   |
| **Loss of Understanding** | The original meaning fades. "I know how to use it, but not why it works."  |
| **Rediscovery**           | Someone questions the formalism. "Why are we doing it this way?"           |

We are often in the **loss phase** — surrounded by formalisms we no longer understand.

The loss does not happen when a thing is written down. Formalisation is still understanding — it is the encounter, put into words. The loss happens at **inheritance**: the structure arrives and the encounter does not. The heir receives the benefit without the wall, and a rule that survived something becomes a rule that merely exists.

### A.2 The Danger of Formalisms

Formalisms are not evil. They are tools. But tools can become **cages**.

| Danger                               | Example                                      |
| ------------------------------------ | -------------------------------------------- |
| Using what exists, not what is right | "ROS uses quaternions, so I will too."       |
| Accumulating without questioning     | Copy-pasting code you do not understand.     |
| Solving problems you do not have     | Adding distribution when you have one robot. |
| Forgetting the original meaning      | `F = ma` is memorized, but do you feel it?   |

Hatch rejects accumulated complexity. Every component must be derived from first principles, not copied from convention.

### A.3 Hatch's Position

> *"No formalism shall be used without understanding. If you cannot explain what a number means to a beginner, the representation is inappropriate for that context."*

Hatch is not anti-formalism. It is anti- **blind formalism**.

| Accept                    | Reject                                 |
| ------------------------- | -------------------------------------- |
| Rotation vectors          | Quaternions (unless hidden internally) |
| Direct function calls     | Serialization between components       |
| Lazy evaluation           | Periodic polling                       |
| Event-driven architecture | ROS-style topic discovery              |
| One arm per scene         | Multi-robot complexity without need    |
| URDF as single scene file | Separate world/launch/config files     |

What is rejected is polling for *change*. The render timer checks a flag that
only a transform change can set; when nothing moves, it reads one boolean and
returns. See `architecture.md`, the render loop.

### A.4 The Purist's Question

Before adding any formalism to Hatch, ask:

1. *"Do I understand this — truly, not just how to use it?"*
2. *"Is there a simpler representation that is more human-understandable?"*
3. *"Am I solving a problem I actually have, or a problem someone else solved?"*
4. *"If this formalism disappeared tomorrow, could I rebuild it from first principles?"*

If the answer to any of these is "no," the formalism does not belong in Hatch.

### A.5 The Full Cycle

> *"From understanding to formalism, then from formalism to understanding."*

Hatch is an attempt to make the re-entry cheaper. It cannot complete the cycle for anyone. Structure accumulates; understanding does not. Each reader who understands has entered at the beginning, alone, and what they leave behind is the structure they wrote.

It is not a perfect platform. It is an **honest** platform.

And honesty is the foundation of good engineering.

---

Hatch is honest about its current limitations. For the factual list of
known gaps and the architectural reasons behind them, see
`architecture.md` Part Eight.

---

## Closing

> *"A platform is not defined by what it can do. It is defined by what it will not do — and why."*

Hatch does one thing well: **make a single robot's mind transparent, efficient, and easy to program.**

It is not complete, and the gaps are listed rather than hidden. They are not oversights — they are areas where the platform will grow as understanding deepens and pain points reveal themselves.

From this foundation, everything else grows.

The Stubborn Student

---

*Hatch (孵) 🐣 — built to understand, built to see.*
