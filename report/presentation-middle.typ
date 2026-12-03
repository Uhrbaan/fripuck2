#import "@preview/typslides:1.3.3": *

#show: typslides.with(
  font: "Inter",
  link-style: "color",
  show-progress: true,
)

#show figure.caption: it => v(1em) + text(size: .8em)[_#it _]
#show raw.where(block: true): set text(size: .8em)
#set table(columns: 2, align: left, inset: 5pt)

#front-slide(
  title: "Fripuck",
  subtitle: [Improving the e-puck2 robot as an educational tool:\ December Update.],
  authors: [Léonard Clément],
  info: [#link("https://github.com/Uhrbaan/fripuck2")],
)

#table-of-contents()
#title-slide[
  Live Demos: What Fripuck Can Do
]

#slide(title: [Classic Navigation: Wall & Line Following])[] // Combines Proximity + Ground sensors
#slide(title: [8-Bit Synth: Music via MML Notation])[]
#slide(title: [Jedi-Force: On-Board Lua vs. Remote Python])[] // Side-by-side latency comparison!
#slide(title: [Voice Control: Mic Streaming to AI])[]

#title-slide[
  Under the Hood: Architecture & Limits
]

#slide(title: [System Overview: How the Pieces Fit])[]
#slide(title: [Built to Extend: APIs & Integration])[]
#slide(title: [Hardware Reality: Bottlenecks & Limits])[]

#title-slide[
  The Upgrade: Performance & New Features
]

#slide(title: [Speed: Throughput & Latency Gains])[] // Combines Throughput + Latency
#slide(title: [Developer Experience: Modern APIs & Libraries])[]
#slide(title: [Precision: Discrete Movement & Audio Streams])[]
#slide(title: [On-Board Scripting & Legacy Parity])[]

#title-slide[
  The Road to June: 5-Month Plan
]

#slide(title: [Dec -- Feb: Core Development & Integration])[]
#slide(title: [Feb -- May: Testing & Student Assistance])[]
#slide(title: [May -- June: Final Polish & Report])[]

#focus-slide([Questions ?])
#focus-slide([Thank you for your attention !])

// Les choses à faire:
// - Démo (eg. reconnait commande vocale)
// - Nombres quantitiatifs de l'amélioration
// - Timeline sur le semestre restant
// - Méthodologie pour valoriser les tickets de soutien/problèmes github (pour avoir une mesure du succès)
// - Montrer ce que permet le nouveau firmware pour des projets, que on ne pouvait pas avant.
// - Comment on peut demander aux étudiants les limitations et ce qui est possible de faire
// - Montrer les fonctionnalités que les étudiants ont utilisé

// = Démo
// - Parler au robot, allumer LED
// - faire ring de senseures, quand proche fait un son
// - ...
