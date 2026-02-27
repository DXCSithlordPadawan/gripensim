# SAAB Gripen Exterior AI Image Prompts for Unity Flight Simulation

The following prompts are designed to generate high-quality reference images and textures for the exterior of the SAAB Gripen, broken down by aircraft components and viewing angles. This modular approach allows you to build a complete 3D model with proper textures for your Unity-VRlines flight simulation project.

---

## Part 1: SAAB Gripen C/D Exterior Components

### 1.1 Full Three-Quarter Front View (Left Side)

**Prompt:**
"SAAB Gripen C/D fighter jet exterior, three-quarter front view from left side showing complete aircraft profile, delta wing configuration visible, single Volvo RM12 engine exhaust at rear, vertical tailfin with Swedish roundel, intake ducts on both sides of fuselage, nose cone with radar dish housing, left wing showing 40-degree sweep angle, daytime lighting with sun from right side creating realistic shadows, blue Scandinavian sky background, photorealistic military aircraft texture, high-resolution suitable for main 3D model reference, 4K resolution, clean edges."

**Use Case in Unity:** This serves as the primary reference image for modeling the overall aircraft silhouette. The three-quarter angle provides the most comprehensive view of the aircraft's form and is commonly used as the "parking" or "overview" camera angle in flight simulations.

### 1.2 Front Nose and Radar Assembly

**Prompt:**
"SAAB Gripen C/D nose section close-up, forward view showing nose cone with PS-05/A radar housing, rounded radome in gray radar-absorbing material,两侧 intake ducts visible with internal ducting visible, cockpit canopy showing from exterior, pilot silhouette barely visible through glass, metallic gray fuselage paint with subtle panel lines, daytime lighting, high-resolution texture suitable for nose cone 3D modeling, 4K resolution, clean cut at fuselage transition."

**Use Case in Unity:** This detailed nose section allows for accurate modeling of the radar dome geometry. The texture can be applied to the front section of the fuselage mesh, with the radar dish geometry added separately.

### 1.3 Cockpit Canopy (Exterior View)

**Prompt:**
"SAAB Gripen C/D canopy exterior, bubble-shaped canopy from outside showing pilot position inside, transparent glass with blue sky reflection, anti-glare coating visible, canopy frame in metallic gray, jettisonable canopy hinge mechanism visible at rear, aerodynamic contour matching fuselage, daytime lighting with sunlight reflection on glass surface, photorealistic, high-resolution texture for canopy 3D mesh, 4K resolution."

**Use Case in Unity:** The canopy texture includes transparency and reflection properties. Unity's shader system can adjust the glass opacity based on lighting conditions and allow the player to see the pilot model from external cameras.

### 1.4 Main Wings (Upper and Lower Surfaces)

**Prompt:**
"SAAB Gripen C/D wing surface detail, upper surface of delta wing showing 40-degree sweep, gray metallic paint with darker gray anti-radar coating on leading edges, surface panel lines, navigation lights embedded in wingtip (red on left, green on right), missile rail attachment points visible on wing hardpoints, fuel tank pylon locations, daytime lighting from above, high-resolution texture suitable for wing surface modeling, 4K resolution, clean rectangular cut."

**Use Case in Unity:** Wing textures require multiple views (upper, lower, leading edge, trailing edge) to properly map onto 3D geometry. The wingtip navigation lights can be made emissive in Unity for nighttime visibility.

### 1.5 Tail Section and Vertical Stabilizer

**Prompt:**
"SAAB Gripen C/D tail section, vertical stabilizer (tailfin) showing Swedish air force roundel (blue and yellow cross on white circle), single engine exhaust nozzle at center, horizontal stabilizers (canards) visible in deployed position, gray metallic finish with darker exhaust heat discoloration around engine nozzle, daytime lighting, rear three-quarter view, photorealistic, high-resolution texture for tail assembly, 4K resolution."

**Use Case in Unity:** The tail section is highly visible from behind the aircraft. The Swedish national markings can be extracted separately and applied as decals that players can customize (for different squadrons or nations).

### 1.6 Engine Exhaust and Rear Fuselage

**Prompt:**
"SAAB Gripen C/D engine exhaust, rear view looking directly into single Volvo RM12 turbofan engine nozzle, circular afterburner nozzle with inner cone, heat discoloration marks around exhaust, slight oxidation coloring on metal surfaces, gray to dark gray gradient on metal, ambient lighting, straight-on rear view, photorealistic, high-resolution texture for engine area, 4K resolution."

**Use Case in Unity:** The engine exhaust texture includes heat damage patterns that can be enhanced with emissive effects in Unity to simulate afterburner glow. This is particularly effective during takeoff and combat maneuvers.

### 1.7 Landing Gear Assembly (All Three)

**Prompt:**
"SAAB Gripen C/D landing gear, nose gear assembly with twin wheels, main gear assembly with single wheel (port side), oleo-pneumatic struts, hydraulic lines, gear doors in closed and open positions, gray paint with wear marks on wheel surfaces, daytime hangar lighting, multiple angles including retracted position inside wheel well, photorealistic, high-resolution textures for each gear component, 4K resolution."

**Use Case in Unity:** Landing gear textures require both retracted and extended states. Unity can animate between these states, with the gear door textures showing the interior of the wheel well when retracted.

### 1.8 Air Intakes and Ventral Area

**Prompt:**
"SAAB Gripen C/D ventral surface and intakes, underside of aircraft showing both side air intakes, ventral intake ramp mechanism, centerline weapon pylon, ejection chute cover, fuselage belly showing radar-absorbing material texture, ground reflection visible, slightly angled underside view, daytime lighting, photorealistic, high-resolution texture for belly and intake modeling, 4K resolution."

**Use Case in Unity:** The ventral view is essential for ground attack perspectives and aircraft carrier operations (if applicable). The intake textures show the internal ducting visible from below.

### 1.9 External Weapons and Hardpoints

**Prompt:**
"SAAB Gripen C/D external stores, AIM-9 Sidewinder missiles on wingtip launch rails, centerline fuel tank, RB-15 anti-ship missiles on underwing hardpoints, missile details including warhead, fins, seeker head, launching rail, fuel tank showing refueling probe, gray military finishes, daytime lighting, weapons pylons visible, photorealistic, high-resolution textures for ordnance modeling, 4K resolution."

**Use Case in Unity:** Weapon textures can be swapped based on mission loadout. Unity's loading system can attach different ordnance meshes to the hardpoints based on player selection.

---

## Part 2: SAAB Gripen E/F Exterior Components

The Gripen E/F features significant exterior changes including a larger fuselage, increased wing area, upgraded engine, and revised avionics housing. These prompts reflect those differences.

### 2.1 Full Three-Quarter Front View (Right Side)

**Prompt:**
"SAAB Gripen E/F fighter jet exterior, three-quarter front view from right side showing updated design, longer fuselage compared to C/D, enlarged delta wing with increased area, single General Electric F414 engine (larger exhaust), updated avionics hump on spine, new electronic warfare (EW) equipment housing, revised canopy shape, Swedish air force camouflage scheme, daytime lighting with blue sky background, photorealistic next-generation fighter texture, high-resolution reference image, 4K resolution."

**Use Case in Unity:** This serves as the primary reference for the Gripen E/F variant. The longer fuselage and larger wings are immediately distinguishable from the C/D and provide the baseline for the updated model.

### 2.2 Extended Nose and Updated Radar

**Prompt:**
"SAAB Gripen E/F nose section, extended forward fuselage accommodating larger radar (ES-05 AESA), updated radome shape with sharper angle, dual襟翼 intake design, improved aerodynamics, gray radar-absorbing material, daytime lighting, front-quarter view showing revised geometry, photorealistic, high-resolution texture for new nose design, 4K resolution."

**Use Case in Unity:** The Gripen E/F features the advanced ES-05 Raven AESA radar with an updated radome. This texture reflects the modernized avionics suite visible externally.

### 2.3 Updated Canopy and Cockpit Structure

**Prompt:**
"SAAB Gripen E/F canopy exterior, revised bubble canopy with improved visibility, darker tint for enhanced pilot comfort, updated canopy frame structure, wider field of view for pilot, external pilot helmet visible (optional), reflective glass surface showing sky, daytime lighting, photorealistic next-generation cockpit canopy, high-resolution texture, 4K resolution."

**Use Case in Unity:** The wider canopy provides better visibility in VR. The texture includes the improved framing and can be paired with the interior cockpit textures for a complete experience.

### 2.4 Enlarged Wing Structure

**Prompt:**
"SAAB Gripen E/F wing detail, larger delta wing with increased area (approximately 30% more than C/D), updated leading edge with leading edge extensions (LERX), revised wingtip design with integrated electronics, updated weapon pylon positions, gray metallic finish with updated camouflage, daytime lighting from above, photorealistic, high-resolution texture for enlarged wing surface, 4K resolution."

**Use Case in Unity:** The larger wing area affects flight modeling in Unity. The texture provides the visual reference for the updated wing geometry, which impacts maneuverability calculations in the simulation.

### 2.5 Updated Engine Exhaust

**Prompt:**
"SAAB Gripen E/F engine exhaust, larger General Electric F414 afterburner engine, increased diameter exhaust nozzle compared to C/D, improved cooling vents around exhaust, heat discoloration patterns on metal surfaces, darker gray to black gradient near nozzle, rear three-quarter view, daytime lighting, photorealistic, high-resolution texture for new powerplant, 4K resolution."

**Use Case in Unity:** The F414 engine produces more thrust and has a distinct visual signature. The exhaust texture includes the enhanced thermal effects that can be animated during afterburner engagement.

### 2.6 Spine and Avionics Housing

**Prompt:**
"SAAB Gripen E/F dorsal spine, enlarged avionics housing on upper fuselage spine housing electronic warfare systems, updated satellite communication (SATCOM) antenna, integrated air intake for cooling, smoother contour than C/D, gray metallic finish matching fuselage, daytime lighting, side view showing spine profile, photorealistic, high-resolution texture for upper fuselage, 4K resolution."

**Use Case in Unity:** The updated avionics suite is a key visual distinction. This texture helps differentiate the E/F from the C/D variant in the simulation.

### 2.7 Updated Landing Gear

**Prompt:**
"SAAB Gripen E/F landing gear, reinforced nose gear for increased weight, updated main gear with larger wheels (necessary for higher takeoff weight), revised gear door geometry, same gray paint scheme with updated hydraulic components, daytime hangar lighting, multiple angles showing both retracted and deployed positions, photorealistic, high-resolution textures for gear assemblies, 4K resolution."

**Use Case in Unity:** The stronger landing gear accommodates the heavier E/F variant. Unity's gear animation should reflect the slightly different door operation compared to the C/D.

### 2.8 New Weapons Integration

**Prompt:**
"SAAB Gripen E/F external stores integration, Meteor beyond-visual-range missile (BVRA) on centerline, IRIS-T missiles on wing hardpoints, updated weapon pylons with improved aerodynamics, fuel tanks with updated geometry, drone integration points visible, modern weapon finishes, daytime lighting, weapons loadout view, photorealistic, high-resolution textures for new ordnance, 4K resolution."

**Use Case in Unity:** The Gripen E/F carries the Meteor missile with its distinctive ramjet propulsion. This provides new visual elements for the weapons loading screen and in-flight weapon selection.

---

## Part 3: Universal Components and Variations

### 3.1 Camouflage and Livery Options

**Prompt:**
"SAAB Gripen C/D or E/F base camouflage texture, Swedish air force gray-green tactical camouflage pattern (splinter pattern), standard NATO gray overall scheme, squadron markings including roundels, individual aircraft numbers, tail codes, high-resolution livery texture, panel line details, national flag decals, weathering effects, photorealistic, 4K resolution."

**Use Case in Unity:** Base camouflage textures can be overlaid with squadron-specific decals. Unity's material system can swap between different camouflage schemes without requiring new geometry.

**Additional Livery Prompts:**

**Swedish Air Force (Flygvapnet):**
"SAAB Gripen Swedish livery, blue and yellow national roundel on wings and tail, Swedish crown emblem on fuselage, 'SWEDEN' text option, RBSF wing roundels, squadron codes in black, weathered appearance typical of operational aircraft."

**Brazilian Air Force (Força Aérea Brasileira):**
"SAAB Gripen Brazil livery, green and yellow national roundel, Brazilian flag on tail, blue fuselage band, FAB designation markings, Portuguese text, tropical weathering, photorealistic."

**South African Air Force:**
"SAAB Gripen South Africa livery, springbok emblem, green and yellow roundels, air force crest on tail, South African flag markings, desert weathering, photorealistic."

**Royal Thai Air Force:**
"SAAB Gripen Thailand livery, blue and red national colors, Thai roundel, royal crest, Thai text markings, tropical climate weathering, photorealistic."

### 3.2 Damage and Weathering States

**Prompt:**
"SAAB Gripen battle damage texture, bullet hole patches, paint chipping on leading edges, exhaust staining on tail, sun-faded paint sections, rust spots on metal surfaces, worn radar absorbing material, operational wear typical of combat aircraft, high-resolution damage overlay, photorealistic, 4K resolution with alpha channel."

**Use Case in Unity:** Damage textures can be overlaid on clean aircraft textures based on gameplay events. Unity's shader can blend damage textures progressively as the aircraft takes hits.

### 3.3 Night and Low-Light Exterior Views

**Prompt:**
"SAAB Gripen C/D or E/F night exterior, aircraft parked on tarmac at night, navigation lights glowing (red port, green starboard, white tail), anti-collision beacon flashing, formation lights visible, cockpit interior light leaking through canopy, moonlight illumination on aircraft surface, blue-ish night sky with stars, photorealistic, high-resolution night texture, 4K resolution."

**Use Case in Unity:** Night exterior views are essential for carrier operations and night mission briefings. The various lights can be made emissive in Unity and animated to blink or glow.

### 3.4 Afterburner and Combat Effects

**Prompt:**
"SAAB Gripen afterburner engagement, dual afterburner flames from engine exhaust, orange and yellow flame cone, heat shimmer effect visible, smoke trails from wingtips during high-G maneuvers, missile smoke trails in blue-white, combat damage smoke from damaged aircraft, photorealistic engine effects, high-resolution with transparent edges for overlay, 4K resolution."

**Use Case in Unity:** Afterburner effects are rendered as particle systems in Unity. These reference images help calibrate the color and shape of the flame effects.

---

## Part 4: Unity Implementation Guidelines

### Texture Naming Convention

Establish a consistent naming convention for all assets to maintain organization within the Unity project. Recommended structure includes the variant prefix (GripenCD or GripenEF), followed by the component name (Wing, Fuselage, Canopy), then the view angle (Upper, Lower, Front, Rear, Left, Right), and finally the lighting condition (Day, Night, Dawn, Dusk). For example, a file might be named "GripenCD_Wing_Upper_Day.png" or "GripenEF_Engine_Rear_Afterburner.png."

### Resolution Requirements

For optimal quality in VR applications, texture resolution should follow specific guidelines. Primary aircraft surfaces require 4096 x 4096 pixels (4K), secondary surfaces require 2048 x 2048 pixels (2K), while detailed components such as weapons and landing gear require 1024 x 1024 pixels (1K). HUD overlays and cockpit displays require 2048 x 2048 pixels with transparent backgrounds.

### Normal Map Generation

AI-generated images serve as albedo (color) textures in Unity. For realistic lighting on 3D geometry, normal maps should be generated from these base textures using Unity's material system or external tools. The panel lines, rivets, and surface detail visible in the reference images provide the depth information needed for normal map generation.

### Material Setup

Different aircraft surfaces require different Unity material types. Metallic surfaces (fuselage, wings) use Standard shader with high metallic values and low smoothness. Glass surfaces (canopy) use Transparent shader with appropriate alpha and reflection settings. Emissive surfaces (lights, displays) use Emission shader with appropriate color values. Finally, decals (markings, roundels) use Decal shader with appropriate projection.

By generating these images in the modular fashion described above, you will have a comprehensive library of reference textures and reference images to build an accurate and visually impressive SAAB Gripen for your Unity-VRlines flight simulation project.