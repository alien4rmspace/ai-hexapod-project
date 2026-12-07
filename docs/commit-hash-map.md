# Old commit hashes

On 2026-12-06 every commit message in this history was rewritten to drop a co-author line.
The files did not change, but every commit hash did. Hashes cited in the docs, in code comments,
in the CAD's STEP file names (such as `_558e724`) and in commit messages from before then are
the old ones: look them up here. Oldest first.

| Old | New | Date | Commit |
|---|---|---|---|
| `9b747d9` | `78d2e07` | 2026-11-24 | Add MuJoCo hexapod gait simulator |
| `4a6aa42` | `6e5c9a8` | 2026-11-25 | Add payload option to the simulator |
| `770476b` | `704f9f0` | 2026-11-25 | docs: hexapod CAD brief, design and plan |
| `cf21f33` | `c329510` | 2026-11-25 | feat(cad): parameters and stances from the brief |
| `756403a` | `f4f651d` | 2026-11-25 | docs: stance angles agree with the brief within 0.75 deg |
| `f0392c9` | `266c7e4` | 2026-11-25 | feat(sim): take robot geometry and gait stance from cad.params |
| `f749e7c` | `6ee3d7e` | 2026-11-25 | feat(sim): use CAD mass properties when cad/out/mass_properties.json exists |
| `e383a33` | `0ade7f5` | 2026-11-25 | feat(cad): toolchain pin, BuiltPart record and MuJoCo renderer |
| `d356480` | `6d503cd` | 2026-11-25 | feat(cad): M3 and bearing helpers with nut-wall check |
| `5273c9e` | `f963123` | 2026-11-25 | fix(cad): nut-wall check ignores the coaxial M3 bolt hole |
| `5ff2209` | `cc9aa07` | 2026-11-25 | feat(cad): servo geometry and bought parts from STEP or datasheet |
| `8502223` | `fa8b8c5` | 2026-11-25 | feat(cad): femur link |
| `9a96964` | `970f0ea` | 2026-11-25 | fix(cad): femur numbers in params, MIN_WALL, support-free print pose |
| `2ceadf9` | `3082ffd` | 2026-11-25 | fix(cad): femur idler cheek MIN_WALL lip, hip stack centred |
| `17ca6f4` | `7e1ccb7` | 2026-11-25 | feat(cad): coxa bracket carrying the femur servo |
| `337fa5e` | `a605df4` | 2026-11-25 | fix(cad): slotted holder plates and centre-screw holes so riders slide on (R19) |
| `b9ce692` | `4d8573a` | 2026-11-25 | fix(cad): captured nut slots and axial assembly play at every joint (R21, R22) |
| `4b781bc` | `7534eb5` | 2026-11-25 | feat(cad): tibia and TPU foot cap |
| `1ee5644` | `ba73f57` | 2026-11-25 | fix(cad): knee range starts at 28 deg, where the tibia clears (R26) |
| `deb8618` | `8797bbe` | 2026-11-25 | docs: knee range follows the printed tibia's 27.1 deg fold limit |
| `2496105` | `f0eaf25` | 2026-11-25 | feat(cad): leg assembly with FK match and range-of-motion sweep |
| `8a9016f` | `29c6eda` | 2026-11-25 | test(cad): drop an unused import from the leg tests |
| `8ebee8f` | `24c9ecf` | 2026-11-25 | fix(cad): coupled knee limit and lay-in cable slots (R27, R28) |
| `8860e47` | `861b8c6` | 2026-11-25 | fix(cad): tie the knee lead at both ends of the hip loop, clear of its slots |
| `07c197e` | `3bd5e6c` | 2026-11-25 | fix(cad): knee lead runs under its bracket tie before leaving the arm |
| `e5e7dfa` | `4110f61` | 2026-11-26 | feat(cad): body plates, spacers, hip mounts and arm pad |
| `d46af48` | `6767172` | 2026-11-26 | fix(cad): flush spacer heads, solid floor under the arm pad, tie off the edge |
| `1626c49` | `24a2f91` | 2026-11-26 | feat(cad): battery rail, electronics deck and lidar placement |
| `722843c` | `b037176` | 2026-11-26 | fix(cad): kill switch strap over the switch, XT60 reachable at every rail position, adapter port room |
| `2f97a5f` | `5be93fe` | 2026-11-26 | feat(cad): whole-robot assembly with clearance and collision checks |
| `f5d18e8` | `eb623b9` | 2026-11-26 | fix(cad): adjacent-leg check per ruling R34 |
| `95e2cbc` | `cb21230` | 2026-11-26 | fix(cad): every part check in run_all |
| `769be75` | `f236951` | 2026-11-26 | feat(cad): coxa range ±42 per user (R36, R37) |
| `4d523f1` | `b37a33a` | 2026-11-26 | feat(cad): mass, CoM and inertia report; sim uses CAD masses |
| `1e55a81` | `f313d7b` | 2026-11-26 | fix(cad): fuse back beside the XT60, no-arm CoM limit 15 mm (R39) |
| `1d03ee5` | `5ca6944` | 2026-11-26 | fix(cad): mass numbers row reported, hash stays hard |
| `27c8984` | `afc6b0a` | 2026-11-26 | feat(cad): beam-theory foot deflection check |
| `d780294` | `ee47dab` | 2026-11-26 | fix(cad): stiffness samples the femur's neck, reports bending stress (R42) |
| `bdd8b2e` | `5816724` | 2026-11-26 | feat(cad): URDF and MJCF from the CAD |
| `dc9b078` | `8d8a43e` | 2026-11-26 | fix(cad): no base–coxa self-contact in the MuJoCo models (R44) |
| `2f1ffe9` | `0ad605d` | 2026-11-26 | feat(cad): build script, STEP export, BOM and README |
| `9490aa6` | `6606ae4` | 2026-11-26 | fix(cad): params compute their documented formulas; counts from their lists |
| `562bba1` | `1acaa6f` | 2026-11-26 | fix(cad): guard vendor STEPs on the way in; flag the STEP-trimmed prints |
| `c3a2697` | `ed7b656` | 2026-11-26 | fix(cad): checks for the final review: clearance, battery past the legs, rear boss, errors |
| `b649f1c` | `008de49` | 2026-11-26 | fix(sim): default payload on the CAD torso box; stale warning when writing the model |
| `305d4af` | `96f2cfc` | 2026-11-26 | docs: the READMEs for the final review |
| `b57c854` | `9c47750` | 2026-11-26 | docs: decisions made while the user was away (coxa ±42, Tasks 14–17, final review) |
| `7c9120f` | `f6eaf25` | 2026-12-02 | feat(cad): battery_cap, the 4S2P pack's 26650 end caps |
| `c1eb444` | `e87a1fd` | 2026-12-02 | docs: SO-101 arm design (decided while the user was away) |
| `5929f68` | `3d60ce4` | 2026-12-02 | docs: SO-101 arm implementation plan; design notes from the builder check |
| `72d6346` | `3d74bc3` | 2026-12-02 | feat(arm): SO-101 model data, vendor manifest and fetch script |
| `e47a404` | `882e19b` | 2026-12-02 | feat(arm): two-part SO-101 base on the arm pad, shoulder sweep check |
| `2009cc8` | `895f205` | 2026-12-02 | fix(arm): pan servo lead in the shoulder sweep, plugs reported |
| `78a83ce` | `1f91ce2` | 2026-12-02 | feat(arm): shared SO-101 kinematics, IK, statics and collision shapes |
| `8bb3b2b` | `850c867` | 2026-12-02 | feat(arm): stowed pose, pick clearance, lidar shadow and mass from the real SO-101 |
| `0070abe` | `1bc0276` | 2026-12-02 | docs(arm): the stow screen's and search's docstrings say what the data shows |
| `2075fae` | `b85f340` | 2026-12-02 | fix(arm): screen kernel in cad.arm_screen, self-contact tests, D5 tie-break in the spec, clone-safe JSON test |
| `fb43e46` | `17b8cf2` | 2026-12-02 | feat(sim): the SO-101 on the robot in MuJoCo, 24 servos |
| `2600c5f` | `13927fe` | 2026-12-02 | fix(sim): the arm collides with the legs and itself |
| `a627515` | `67d966e` | 2026-12-02 | feat(sim): scripted SO-101 pick and the arm spec tests |
| `f8858d4` | `5fae5c7` | 2026-12-02 | fix(arm): CAD pick checks use the script's grasp poses; track camera frames the arm |
| `e184c12` | `dcd3514` | 2026-12-02 | feat(arm): SO-101 in the CAD export, build, BOM and READMEs |
| `982ae55` | `e9a92f8` | 2026-12-02 | docs(arm): the stow's holding torque against its 25 % allowance |
| `52da273` | `1f736bb` | 2026-12-02 | fix(arm): final review — clean-clone skips, legs vs the arm base, docs and comments |
| `ed14119` | `85ccaec` | 2026-12-02 | docs: SO-101 arm decisions made while the user was away |
| `b2d4da5` | `495b152` | 2026-12-02 | feat(telemetry): judge servo load on a 1 s RMS, not a plain average |
| `3ac9a68` | `0609cbd` | 2026-12-02 | feat(arm): a servo spec per arm joint, the shoulder lift an STS3250 |
| `d63b990` | `dfd4083` | 2026-12-02 | test(arm): the 150 g hold's load guard for the STS3250 shoulder lift |
| `9baee47` | `46feb12` | 2026-12-02 | feat(arm): the shoulder link carries the STS3250's extra 19.5 g |
| `16c98c4` | `ec405f6` | 2026-12-02 | feat(arm): torque checks against each arm joint's own servo |
| `feb78ed` | `e214b44` | 2026-12-02 | feat(arm): crush ribs hold the pan servo in the base and collar |
| `5881d8e` | `eb7089a` | 2026-12-02 | fix(arm): the tower's crush ribs on flat housing only |
| `16d37b9` | `9de3b4c` | 2026-12-02 | docs: closed-box body spec, figures and plan |
| `f99b4ce` | `66f1fab` | 2026-12-02 | docs: leg redesign spec and plan |
| `52a2bdf` | `33c8e86` | 2026-12-02 | docs(plan): pre-flight rulings: LC1 through the unit-load method from Task 4; LC2 tests where the box allows |
| `c49b7f8` | `db3dac6` | 2026-12-02 | feat(stiffness): load cases LC1-LC3 and direction-aware allowables |
| `7800f88` | `b1a611b` | 2026-12-02 | feat(arm): crush-rib fit and grip-load checks for the pan servo |
| `99498ad` | `0c6ba4c` | 2026-12-02 | feat(stiffness): Prandtl torsion on the skin raster, plate-couple and Bredt helpers |
| `6c39dc9` | `986d898` | 2026-12-02 | fix(stiffness): torsion raster rejects sliver sections; thin-strip Roark test |
| `405fc6f` | `5da6b0a` | 2026-12-02 | feat(body): shell FE solver validated against beam theory and Bredt |
| `258d567` | `594485f` | 2026-12-03 | docs(arm): BOM servo counts, crush-rib assembly, STS3250 notes and the decisions addendum |
| `f34f2cb` | `9cd6329` | 2026-12-03 | docs(arm): README arm figures follow the STS3250 shoulder lift |
| `49e5690` | `8bf7ff7` | 2026-12-03 | docs(plan): Task 3 ruling - series-mean stiffness for deflection, weakest sample for stress |
| `0fde8ca` | `d7718ef` | 2026-12-03 | feat(stiffness): LC1-LC3 on both bending axes and torsion, direction-aware strength rows |
| `490938a` | `720ed1d` | 2026-12-03 | docs(plan): Task 3 review rulings - stress at the stress sample's own s and layer direction |
| `42b1990` | `c80a003` | 2026-12-03 | fix(stiffness): stress at the stress sample's own section; layer direction by that sample |
| `56ddc0b` | `df9ca7a` | 2026-12-03 | feat(body): shell model of the body and its load cases |
| `e3d43de` | `61c3bbf` | 2026-12-03 | fix(arm): pan twist row, exact rib bearing area, chamfer re-measure, BOM mass note |
| `bebc55f` | `7b00875` | 2026-12-03 | docs(arm): STS3250 facts, grip figures and the decisions addendum's results |
| `f153d4f` | `5f42312` | 2026-12-03 | docs(arm): the BOM's arm links hold five servos, not six |
| `2971dcf` | `1c81fd0` | 2026-12-03 | fix(body): body model reads mirror edges alike, caps only the wall, pad rows checked against the mesh |
| `d36c067` | `8673701` | 2026-12-03 | docs(arm): Fin-Ray gripper design and plan |
| `041ded2` | `50fb201` | 2026-12-03 | feat(arm): read the Fin-Ray gripper's 3MF and write its STLs |
| `357d9a0` | `50c6806` | 2026-12-03 | feat(arm): the Fin-Ray jaws and finger plates in the arm's links |
| `b10dc40` | `dde8569` | 2026-12-03 | fix(arm): distinct labels for a finger's two plates, Fin-Ray step alignment |
| `baee249` | `1537514` | 2026-12-03 | feat(sim): servo rotor inertia from the SO-101 model, 0.028 kg*m^2 |
| `fcb2684` | `6408e3c` | 2026-12-03 | feat(body): stiffness and mass baselines of today's body, reported rows |
| `83fea75` | `4290fbe` | 2026-12-03 | feat(arm): the Fin-Ray gripper's measured range |
| `12d38a1` | `e207480` | 2026-12-03 | docs(spec,plan): the tibia sweeps in one curve from the knee yoke to the shoulder |
| `09f80e4` | `3492dfc` | 2026-12-03 | feat(femur): Warren-truss web, ring ribs and frames, rounded and chamfered edges |
| `f9887d7` | `9a9051e` | 2026-12-03 | fix(arm): validate the gripper range measure; tip gap for jaw_gaps_mm |
| `a78cb03` | `179da82` | 2026-12-03 | docs(femur): the hip box's windows hang on the STS3250's unverified dimensions |
| `f2aa79c` | `85787f1` | 2026-12-03 | feat(body): hip lobes trimmed to the coxa leads' loops |
| `933165c` | `39ff268` | 2026-12-03 | fix(arm): mesh_distance on degenerate facets; the open end swept in whole degrees |
| `b69e87b` | `a9f26b1` | 2026-12-03 | docs(plan): Task 5 rulings - print-safe idler face, cap wall 2.49, joint nuts open print-up |
| `26bdd43` | `62b4a62` | 2026-12-03 | feat(sim): servo rotor inertia from Rhoban BAM's STS3215 fit, 0.0261 kg*m^2 |
| `91dfa8a` | `2df236e` | 2026-12-03 | feat(arm): collision boxes fitted to the Fin-Ray gripper |
| `6212aa4` | `d290b50` | 2026-12-03 | feat(arm): the tool point on the Fin-Ray finger's face, 3 mm tip clearance |
| `45a2755` | `469c6a4` | 2026-12-03 | feat(body): the closed box's wall layout, its arches, door and bolt points |
| `af260c9` | `ccdc1b2` | 2026-12-03 | fix(arm): finger boxes along the ridge crests; the lower fingertip clears 3 mm |
| `b3974b7` | `5d8dc39` | 2026-12-03 | feat(tibia): the bow and a lattice shank with the foot, built on its own |
| `10767ec` | `dba582f` | 2026-12-03 | fix(tibia): the shank's top block gets its rounded and chamfered edges |
| `5305bf1` | `7a02da9` | 2026-12-03 | fix(arm): 5 mm tip clearance over the plates and finger boxes; IK_DOWN_WEIGHT 0.02 |
| `82b25e2` | `82e9951` | 2026-12-03 | test(arm): the holding test keeps the floor from carrying the gripper |
| `b18476d` | `3f187d4` | 2026-12-03 | test(arm): tool-point test failures name the stale constant |
| `4954805` | `3c197c6` | 2026-12-03 | feat(arm): Fin-Ray gripper masses at the designer's print profile |
| `9990403` | `abf554f` | 2026-12-03 | fix(arm): shared print-density rule; mass report's shoulder figure |
| `d7cce9f` | `cf6f06a` | 2026-12-03 | feat(body): walls hang from the top plate and replace the spacer walls |
| `e4bbdfc` | `38b16ff` | 2026-12-03 | feat(sim): the scripted pick with the Fin-Ray gripper |
| `7137e76` | `2e53a1b` | 2026-12-03 | feat(tibia): two-piece tibia, a swept yoke bolted to the lattice shank at s 85 |
| `b6ef338` | `db13d8e` | 2026-12-03 | fix(arm): fresh-clone gates and wording for the Fin-Ray sim |
| `6083c1b` | `3ca7da4` | 2026-12-03 | feat(body): lattice webs in the walls |
| `7a06325` | `069e3ac` | 2026-12-03 | fix(sim): the pick opens until the fingers clear the item up to its top |
| `7154c72` | `09238b6` | 2026-12-03 | feat(body): the fuse on a structural access panel in the floor |
| `194bedc` | `ed044ff` | 2026-12-03 | feat(body): the fuse panel in the shell model |
| `9b0c812` | `4932ccb` | 2026-12-03 | docs(arm): wrist camera design (Gemini 336 beside the Fin-Ray fixed jaw) |
| `ed25dd1` | `056396e` | 2026-12-03 | docs(arm): twin-jaw gripper design (both jaws move, gear-coupled) |
| `d7511cb` | `1aaf6c3` | 2026-12-03 | feat(tibia): lighten the shank to the mass and swing targets |
| `a462aa0` | `8032f60` | 2026-12-03 | test(body): the fuse panel's counterbore walls keep MIN_WALL |
| `d125392` | `7cae8e0` | 2026-12-03 | docs(arm): twin-jaw gripper and wrist camera implementation plans |
| `c93d625` | `9db33db` | 2026-12-03 | fix(tibia): guard the 6.2 end block, pin the buckling row and the LC1 target |
| `81bfd4e` | `9fc4e2f` | 2026-12-03 | feat(body): skins thinned, hip cores trimmed, isogrid ready (no windows yet) |
| `8a4dde9` | `e1f1aa1` | 2026-12-03 | feat(femur): crush ribs grip the knee servo (R48); its housing counted in torsion |
| `83575c2` | `9f7b6b5` | 2026-12-03 | feat(arm): twin-jaw gear sizing, the pin and the hold and teeth checks (G1, G2, G6) |
| `d5fe09b` | `83cadd9` | 2026-12-03 | fix(checks): the knee rib row names a missing STS3215 STEP |
| `e4be11a` | `1299a78` | 2026-12-03 | fix(arm): tooth stress counts the thinning and the profile shift (G6) |
| `a108bd3` | `84ca498` | 2026-12-03 | fix(arm): twin_jaw names its missing lookups; gear_choice records each module |
| `8310c44` | `7094f54` | 2026-12-03 | feat(body): skins thinned and windowed by the stiffness check |
| `37b2935` | `3e4b1d2` | 2026-12-04 | feat(coxa_bracket): windowed spine, buttress and roof; STS3250 crush ribs (placeholders) |
| `e02e05a` | `096f195` | 2026-12-04 | fix(coxa_bracket): STS3250 ribs along the slide-in, skewed to print lying down |
| `66ee542` | `aecaaf8` | 2026-12-04 | feat(arm): the twin jaws' frames and their involute gear sectors (G1, G2) |
| `018ed14` | `48a0ab0` | 2026-12-04 | fix(arm): sector solids handed out as copies; pin the teeth's designed backlash (G2 review) |
| `acb524a` | `f4dc0f2` | 2026-12-04 | feat(body): crush-rib cradle round each coxa servo's output end (R48) |
| `9bf2acc` | `0b195c2` | 2026-12-04 | feat(arm): twin-jaw jaw A: the stock hub, its gear sector and the Fin-Ray blade mount (G4) |
| `30a27ab` | `bcfaccd` | 2026-12-04 | docs(plan): Task 10 decision - the belly plate on heat-set inserts and a hinge lip (the user's (a)) |
| `5bd558c` | `bbdc3be` | 2026-12-04 | feat(body): walls trimmed by the stiffness check |
| `8728bed` | `2aefd7d` | 2026-12-04 | fix(arm): the travel starts where the blades meet; the carrier keeps its roof (G3 review) |
| `3292334` | `055a75c` | 2026-12-04 | feat(body): the body prints in Polymaker ASA |
| `14ad1f5` | `91bcd59` | 2026-12-04 | feat(body): take the lidar off; its mast's foot stays as the kill switch cradle |
| `546622e` | `bbc1067` | 2026-12-04 | docs(specs): dated note that the lidar came off (2026-12-04) |
| `dc6d8c4` | `5adb75e` | 2026-12-04 | docs(arm): the stowed arm folds on itself, gripper and camera forward |
| `74a791a` | `b31b262` | 2026-12-04 | feat(arm): twin-jaw jaw B on its pin, and the blades mirrored through their thickness (G1, G4) |
| `c4f4978` | `e6df233` | 2026-12-04 | feat(femur): belly plate closes the knee box (R48's locating floor) |
| `ba4380c` | `6c03df9` | 2026-12-04 | docs(arm): the stow-fold plan (S0-S8), and pointers to it from the specs and plans it amends |
| `2194054` | `db7f341` | 2026-12-04 | feat(body): the closed box's goals are hard checks |
| `021dbfe` | `50c9353` | 2026-12-04 | Merge main into feat/body-closed-box (the arm's STS3250 shoulder, crush ribs, rotor inertia) |
| `275c137` | `21c88dc` | 2026-12-04 | docs(body): docstrings, comments and README steps follow HEAD |
| `7d9303d` | `57823c1` | 2026-12-04 | docs(body): the closed box's decisions, its rulings relabelled BR<n> |
| `cdd665d` | `f8a8ece` | 2026-12-04 | fix(body): a NaN stiffness case fails its row |
| `94146d7` | `4f0ac97` | 2026-12-04 | fix(body): a skipped arm pad row is reported, not a hard PASS |
| `8408e2c` | `a14d43e` | 2026-12-04 | fix(body): the fuse panel in python -m cad.body; README figures need the STEP |
| `b2cf10b` | `8e00108` | 2026-12-04 | docs(body): the READMEs' figures from the build after the merge |
| `7920354` | `e6d3aca` | 2026-12-04 | style(body): wrap the render colours under 120 columns |
| `2896821` | `99223f1` | 2026-12-04 | fix(belly_plate): keyed lip, ear crush ribs, M3 x 6 and a 2.1 mm insert skin (Task 10 fix round 1) |
| `ce99d32` | `43600c4` | 2026-12-04 | feat(arm): twin-jaw palm and pin stack, python -m cad.twin_jaw, the gripper part rows (G3, G4, G10) |
| `22d5e17` | `cbbc8ce` | 2026-12-04 | style(body): finish wrapping the render colours |
| `7c1d43b` | `745373f` | 2026-12-04 | docs(body): the user keeps the strict tie rule (BR28) |
| `ded0bb9` | `4587e49` | 2026-12-04 | docs(body): BR45, the fresh-clone figures kept from the final review |
| `3f4022a` | `6b4cb6d` | 2026-12-04 | feat(arm): twin-jaw range, finger gaps and the pick-opening rule (G5) |
| `4cf284a` | `54d0e80` | 2026-12-04 | fix(belly_plate): check each +x stop under both its loads; the arm past the window bears too (Task 10 fix round 2) |
| `8f5281f` | `26d336a` | 2026-12-04 | Merge the lidar removal into main |
| `ed7669d` | `e0f51f1` | 2026-12-04 | docs(body): hip lobes without the cable-loop fan, design and plan |
| `437043e` | `7df8e9b` | 2026-12-04 | feat(body): hip lobes without the cable-loop fan |
| `77be0ed` | `53b2197` | 2026-12-04 | fix(arm): twin-jaw tip point is the middle of the tip edge; faster, exact clash checks (G6 review) |
| `d460c9c` | `3f37f10` | 2026-12-04 | docs: leg redesign in the README, BOM and decisions; mass file refreshed |
| `9143063` | `0a0f8e7` | 2026-12-04 | docs(body): the figures and the record without the fan |
| `ff186a8` | `af72ccd` | 2026-12-04 | fix(leg): the belly plate's render colour, with a test that every leg solid has one; root README masses |
| `64d36c3` | `edaf38f` | 2026-12-04 | feat(arm): twin-jaw collision boxes and the tool point on the mirror plane (G8, G9) |
| `2fbb7c9` | `4a5577c` | 2026-12-04 | docs(body): two comments that still described the fan |
| `d928911` | `f369157` | 2026-12-04 | Merge the hip fan removal into main |
| `9c430e2` | `07e67b5` | 2026-12-04 | feat(arm): twin-jaw part masses and link inertials (G7, G9) |
| `cd4725a` | `31915a4` | 2026-12-04 | fix(femur): side windows stop short of the bridge wall; couple spans carry their plates' shear; F8's test can fail |
| `71efa4e` | `e981c87` | 2026-12-04 | fix(belly_plate): measured +y faces, the groove stop's face under its side's whole share; goes on at knee 90; BOM insert OD; README guidance |
| `59ab944` | `0a3203b` | 2026-12-04 | docs: stale figures in the decisions doc and config (F7); R56's couple shear and costs; R58's groove face |
| `443f644` | `bf5c920` | 2026-12-04 | feat(arm): mimic joints through the kinematics, screens, sim and URDF (G9) |
| `115b82e` | `9c712be` | 2026-12-04 | feat(femur): bar A closes the knee's plug window below; F1: the ear ribs' preload on the rebate stop |
| `99e813b` | `80dc8c3` | 2026-12-04 | docs: bar A as the owner's decision (R64); R59's update, R56's shear note, R58's rebate stop; the build's figures |
| `b4a04a4` | `69e86a3` | 2026-12-04 | docs: the decisions doc's status at the suite's 920 passed, 3 skipped (bar A) |
| `b74bae5` | `b5b5268` | 2026-12-04 | feat(arm): the arm carries the twin-jaw gripper: palm, jaw A, jaw B on a mimic joint (G8, G9) |
| `ce52ea7` | `aa40536` | 2026-12-04 | fix(arm): the stow screen skips the sim's wrist-jaw excludes (S32) |
| `1968029` | `93ab616` | 2026-12-04 | feat(arm): twin-jaw tool depth and pick opening re-measured; both jaws mirror through the pick (G5, G8) |
| `bdc0126` | `84785a2` | 2026-12-04 | feat(coxa_bracket): fillet A under the horn arm and the case-screw fix (R65) |
| `4847752` | `5487841` | 2026-12-05 | feat(belly_plate): the ear's ribs crush 0.1 mm, and the rebate stop's bound in PLATE_ROW (R58) |
| `8326222` | `8748905` | 2026-12-05 | feat(arm): twin-jaw checks rows (hold, teeth, range, mass) and the mass report's gripper line (G6, G7, G10) |
| `0154843` | `7cdf98a` | 2026-12-05 | test(arm): the gripper rows' no-files test clears the cached sim model and asserts it has no meshes (G12 review) |
| `9f05609` | `a8e2be3` | 2026-12-05 | docs: R65 (the coxa bracket's corner and case screws), R58's lighter ear crush, the doc minors and the build's masses |
| `b1def00` | `b91ff8f` | 2026-12-05 | feat(arm): the Gemini 336 from Orbbec's STEP (wrist camera C1) |
| `72088d8` | `21cc8ab` | 2026-12-05 | docs: the bracket fillet's flap over the upper spine window as a named thin wall; why the fill-back stands _EPS proud (R65) |
| `58d5333` | `7c85528` | 2026-12-05 | Merge main into leg-redesign: the closed-box body, no lidar, no hip fan, the arm's STS3250 shoulder |
| `9d82ddc` | `81bd7f8` | 2026-12-05 | feat(body_top): the coxa servo's cradle on the closed-box plate; Task 9's minors (R66) |
| `7cbb907` | `5297c29` | 2026-12-05 | feat(arm): wrist camera ray casting, grasp view and clearances (C3, C5) |
| `8de130b` | `da44790` | 2026-12-05 | build: the merged robot's masses, BOM and figures (R66) |
| `9de0ba4` | `7267f1a` | 2026-12-05 | docs: R66, main merged in and the coxa servo's cradle on the closed-box body; BR47 |
| `6edc478` | `0c74f97` | 2026-12-05 | fix(body_top): without_ribs fails clearly; the lowering test bounds the ribs (Task 13 review) |
| `dea76c9` | `c5d0fc7` | 2026-12-05 | docs: four reported misses; the peak stress drop is the legs'; how the fresh-clone figures were taken (Task 13 review) |
| `bdf638a` | `2f42708` | 2026-12-05 | fix(arm): the grasp view's gap only between apart fingers, gap-only view rule, a strict roll-clearance bound (C2 rulings P8–P11) |
| `4ae5708` | `0d335c7` | 2026-12-05 | fix(arm): the grasp view's fingers count as apart where their faces are a ray grid step apart (C2 ruling P12) |
| `d1b5ae6` | `8901b76` | 2026-12-05 | docs(arm): the wrist camera's SO-101-style raised mount, the view rule, open jaws in the stow |
| `a390767` | `fe5474e` | 2026-12-05 | docs(arm): the wrist camera's right-angle USB-C plug keeps the stow's |y| band (P14) |
| `1751a88` | `d5ed704` | 2026-12-05 | docs: the 210 mm tibia's design and plan (approach A, 2026-12-04) |
| `8942e43` | `696f8bb` | 2026-12-05 | feat(arm): the wrist camera's measured pose on the raised SO-101-style mount (C2, C3) |
| `2355a33` | `e219e91` | 2026-12-05 | feat(leg): 210 mm tibia; low stance 85/110, knee from 26, R27 at 36.5 |
| `0790c93` | `5a70d4f` | 2026-12-05 | fix(arm): the pose search's jaw check stops at its cap, and tests for the per-pick view rule (C3 review, P16) |
| `4a139bc` | `8382217` | 2026-12-05 | docs(arm): the wrist camera at 65 mm, its colour frame clear with the jaws open (P17) |
| `4802485` | `a810c40` | 2026-12-05 | test(sim): the bad-reach case past the 210 mm tibia's reach (0.36; 0.32 now fits) |
| `6a285d9` | `264c9f2` | 2026-12-05 | build: mass file and BOM for the 210 mm tibia |
| `63b7425` | `9e0c252` | 2026-12-05 | test(loads): the stall envelope and side-load cap at the 210 mm tibia |
| `45e214c` | `d7056e6` | 2026-12-05 | docs: the 210 mm tibia in the README and decisions |
| `9af79f2` | `07befc7` | 2026-12-05 | feat(arm): the wrist camera at 65 mm, clear when open: search step 6 and the re-measured pose (C3, P17) |
| `e2e0a1b` | `3633305` | 2026-12-05 | fix(review): the README's commands fit the 210 mm leg; the knee's mid-swing stop on record |
| `6afff0f` | `0484005` | 2026-12-05 | fix(arm): the open view's grid spans each lens's whole field, and the camera re-measured at tilt 20 (C3, P18) |
| `cff2275` | `3b46a96` | 2026-12-05 | docs(arm): the open view's grid spans each lens's whole field at 0.5° (P18) |
| `097a6f9` | `c4e5c97` | 2026-12-05 | docs: keep the knee's 26 deg stop (R67, your call 2026-12-05) |
| `b4aa925` | `9391f62` | 2026-12-04 | feat(body): a tab round each hip's coxa plug window |
| `558e724` | `566dfbc` | 2026-12-05 | docs(body): the plug windows' tabs, their check row, figures and BR48 |
| `fc4058e` | `c9b1d97` | 2026-12-05 | feat(arm): wrist camera bracket on two palm bosses (C2, C5) |
| `d6ef8e9` | `a9335f0` | 2026-12-05 | fix(arm): one grasp-ray source, the boss screws' heads, the case screws' driver paths (C4 review) |
| `63f8563` | `65d8231` | 2026-12-05 | feat(arm): the wrist camera's meshes and mass on the gripper link (C6) |
| `2173b0b` | `6a0ee71` | 2026-12-06 | feat(cad): printed masses as the slicer lays them, the body at 4 walls (R68) |
| `4eda8cf` | `242024c` | 2026-12-06 | feat(arm): the wrist camera's collision box with its plug (C7) |
| `33e9df9` | `3435fed` | 2026-12-06 | feat(sim): the arm_wrist_cam camera and the URDF wrist_cam frame (C7) |
| `7f88e9d` | `787a09c` | 2026-12-06 | feat(femur): the heat-set insert's hole 4.5 mm, from the user's coupon |
| `c9543c3` | `25fcbc1` | 2026-12-06 | build: put the arm's print STEPs in cad/out/step/arm |
| `8aa398c` | `241ca44` | 2026-12-06 | feat(arm): the look-ahead view as a stow rule (C4) |
| `7c363ee` | `f134ad8` | 2026-12-06 | wip(sim): every gait swings in swing_time; STS3250 holds 40 % continuous |
| `5d258c6` | `049f1b1` | 2026-12-06 | Merge main into sim-bam-armature: the sim on the current design |
| `ad1f00b` | `48476bd` | 2026-12-02 | feat(sim): draw the CAD's parts in MuJoCo, looks only |
| `cbb9e90` | `dee2de9` | 2026-12-06 | feat(arm): wrist camera checks rows and cable length (C8, C9) |
| `689fbe5` | `7662efa` | 2026-12-06 | docs(arm): the stow plan takes the user's two decisions and the pre-flight rulings |
| `ea2b0f1` | `a0a6aab` | 2026-12-06 | refactor(arm): the lidar shadow rule (D4) retired with the lidar |
| `4221d6e` | `77b4ff7` | 2026-12-06 | feat(arm): the TPU rest pad the folded forearm lands on |
| `459b2a3` | `7652b67` | 2026-12-06 | feat(arm): the stow's holding torque counts the rest (rule 5) |
| `7c75979` | `f451ba6` | 2026-12-06 | feat(arm): the stow's box lets the gripper reach and the open jaws out above the legs; it points forward and touches only its rest |
| `083a79a` | `a405cee` | 2026-12-06 | feat(arm): the stow folds on its rest, the camera nearest 15 deg down |
| `0bd4e27` | `04c1fb1` | 2026-12-06 | fix(arm): the assembly STEP counts the rest pad's two solids |
| `0b005d8` | `46d7ee4` | 2026-12-06 | fix(arm): the weight gap scans up from 0 g before it bisects (ruling S5-4) |
| `03eb82b` | `627bf10` | 2026-12-06 | feat(sim): the stowed arm walks seated on its rest, its servos on their stow caps, lifted for the pick |
| `4f2bf31` | `0cf9e74` | 2026-12-06 | feat(arm): the pick unfolds elbow-first and folds back onto the rest |
| `4886389` | `c115cb5` | 2026-12-06 | docs(arm): the folded stow, its rest pad and the stowed torque limits |
| `19a5e1e` | `9a9614b` | 2026-12-06 | fix(arm): the pick re-measured with the twin-jaw gripper and the wrist camera |
| `0c6a299` | `f6e4005` | 2026-12-06 | docs(arm): the twin-jaw gripper, its blades, the camera and the rest pad in the BOM |
| `59c4d57` | `d06b493` | 2026-12-06 | docs(arm): the twin-jaw gripper, the wrist camera and the folded stow in the READMEs and the decisions |
| `6e89f37` | `a0c782d` | 2026-12-06 | docs(arm): the decisions credit the user's 2026-12-04 choices and Task 6's heaviest item |
| `745d90a` | `89da177` | 2026-12-06 | fix(arm): the stow weight row can't hide the stow rows; the unfold paths are held over the whole pick zone |
| `dc44916` | `c7e19f5` | 2026-12-06 | fix(arm): the final review's minors: params, wording, markers, tests |
| `fb58d60` | `787f727` | 2026-12-06 | build: refresh mass_properties.json for the final review's params changes |
| `3e1515e` | `278932b` | 2026-12-06 | docs(arm): the decisions doc's status: 150 hard checks, 1104 passed at 787f727 |
| `73d173c` | `7b331b2` | 2026-12-06 | Merge main into arm-finray (Task 10, spec F11): the leg redesign, the closed-box ASA body, the lidar gone, the hip fan gone, R68's slicer-like mass model, R66's masses and BOM, and sim-bam-armature with the CAD visuals |
| `f718081` | `143aab4` | 2026-12-06 | fix(arm): re-measured on main after the merge |
| `30a5f74` | `a686d39` | 2026-12-06 | docs(arm): the status after the merge: 167 hard checks, 1446 passed at 143aab4 |
| `48e6bc5` | `bb23879` | 2026-12-06 | docs(arm): the claw gripper design: our own TPU claws on the twin jaws |
| `e02dbb4` | `652ccb7` | 2026-12-06 | docs: license the project under Apache-2.0 |
