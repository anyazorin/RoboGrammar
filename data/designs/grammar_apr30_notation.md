# Grammar APR30 Symmetric - Formal Notation

## Symbol Key
- **S** - Start symbol (robot)
- **H** - Head part
- **Y** - Body joint
- **B** - Body part  
- **T** - Tail part
- **U** - Body link
- **C** - Connector
- **M** - Mount part
- **E** - Limb end
- **J** - Limb joint
- **L** - Limb link

## Grammar Rules

### Structure Rules
**Rule 0:** `S → H Y B Y T`  
*Create initial robot with head-body-tail structure*

**Rule 1:** `T → B Y T`  
*Append additional body segment before tail*

### Body Construction Rules
**Rule 2:** `B → B M L E`  
*Create body segment with symmetric limb attachments (single mount point with mirror)*

**Rule 3:** `B → B`  
*Create simple body segment without limbs*

### Limb Extension Rules
**Rule 4:** `E → L J E`  
*Extend limb by adding another link segment*

### Termination Rules
**Rule 5:** `E → ε`  
*Terminate limb construction*

**Rule 6:** `T → ε`  
*Terminate tail construction*

**Rule 7:** `H → ε`  
*Terminate head construction*

### Link Size Rules
**Rule 8:** `L → L_normal`  
*Create normal-sized limb link segment*

**Rule 9:** `L → L_long`  
*Create long limb link segment*

### Body Joint Rules
**Rule 10:** `Y → Y_fixed`  
*Create fixed (rigid) body joint*

**Rule 11:** `Y → Y_roll`  
*Create roll (X-axis rotation) body joint*

**Rule 12:** `Y → Y_swing`  
*Create swing (Y-axis rotation) body joint*

**Rule 13:** `Y → Y_lift`  
*Create lift (Z-axis rotation) body joint*

### Limb Joint Rules
**Rule 14:** `J → J_left_roll`  
*Create left-oriented roll limb joint*

**Rule 15:** `J → J_right_roll`  
*Create right-oriented roll limb joint*

**Rule 16:** `J → J_swing`  
*Create swing limb joint*

**Rule 17:** `J → J_acute_lift`  
*Create acute-angled lift limb joint (120 degrees)*

**Rule 18:** `J → J_obtuse_lift`  
*Create obtuse-angled lift limb joint (60 degrees)*

**Rule 19:** `J → J_backwards_lift`  
*Create backward-angled lift limb joint (-60 degrees)*

## Key Difference from Asymmetric Version
The main difference is in **Rule 2**: 
- **Asymmetric:** `B → B M L E M L E` (separate left/right mounts)
- **Symmetric:** `B → B M L E` (single mount with mirror flag)

This means the symmetric version creates limbs that are automatically mirrored, while the asymmetric version allows for independent left and right limb placement.

## Complete Grammar Summary
```
S → H Y B Y T
T → B Y T | ε
B → B M L E | B
E → L J E | ε
H → ε
L → L_normal | L_long
Y → Y_fixed | Y_roll | Y_swing | Y_lift
J → J_left_roll | J_right_roll | J_swing | J_acute_lift | J_obtuse_lift | J_backwards_lift
```