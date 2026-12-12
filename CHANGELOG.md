# Changelog

## v0.36.2

## What's Changed
* Godot 4.8 support: update godot-rust to 0.5.6, run CI on Godot 4.8 and add the new 6DOF angular target methods (no-op for now, see #672) by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/671

**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.36.1...v0.36.2

## v0.36.1

## What's Changed
* keep area space overrides until last body shape exits the area by @sebutaur in https://github.com/appsinacup/godot-rapier-physics/pull/643
* Fix Shape2D collision with a shared resource by @upalvstavai in https://github.com/appsinacup/godot-rapier-physics/pull/650
* feat: add `space_update_queries` to see moves before the next step by @BimDav in https://github.com/appsinacup/godot-rapier-physics/pull/652
* Ship separate editor and export libraries by @dajiaohuang in https://github.com/appsinacup/godot-rapier-physics/pull/646
* Build the CI test extension with serde-serialize by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/661
* Fix character bodies losing the floor among many nearby bodies by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/656
* Pass the body state and user data to force integration callbacks by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/657
* Apply joint body and IK axis changes at runtime by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/658
* Report resting contacts within rounding from rest_info by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/659
* Queue RID frees from other threads until the next step by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/660
* Add a project setting for the solver thread count by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/662

## New Contributors
* @sebutaur made their first contribution in https://github.com/appsinacup/godot-rapier-physics/pull/643
* @upalvstavai made their first contribution in https://github.com/appsinacup/godot-rapier-physics/pull/650
* @BimDav made their first contribution in https://github.com/appsinacup/godot-rapier-physics/pull/652
* @dajiaohuang made their first contribution in https://github.com/appsinacup/godot-rapier-physics/pull/646

**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.36.0...v0.36.1

## v0.36.0

## v0.35.4

## v0.35.3

## What's Changed
* Fixes to area vs area. Ghost collision fix for compound shape. and other fixes. by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/620
* Fix compond nested colliders by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/623


**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.35.2...v0.35.3

## v0.35.2

## What's Changed
* remove experimental threads. Also take out unused code. by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/612


**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.35.1...v0.35.2

## v0.35.1

## What's Changed
* Remove project setting presets by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/609
* add separation ray. by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/611


**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.35.0...v0.35.1

## v0.35.0

## What's Changed
* Fix inertia bug by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/601
* Call remove_collider for each attached collider in PhysicsWorld::remove_rigid_body by @MilesCourtie in https://github.com/appsinacup/godot-rapier-physics/pull/606
* Upgrade to rapier 0.8.35 by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/604
* Expose more stuff from rapier by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/608

## New Contributors
* @MilesCourtie made their first contribution in https://github.com/appsinacup/godot-rapier-physics/pull/606

**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.8.40...v0.35.0

## v0.8.40

## What's Changed
* Source issue fix for 3D softness problem by @Schnorg in https://github.com/appsinacup/godot-rapier-physics/pull/590
* Fix for center of mass to match godot by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/591
* Fix for leaked bodies on state import by @68317fa2 in https://github.com/appsinacup/godot-rapier-physics/pull/596

## New Contributors
* @68317fa2 made their first contribution in https://github.com/appsinacup/godot-rapier-physics/pull/596

**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.8.39...v0.8.40

## v0.8.39

## What's Changed
* Udpate to latest rapier and parry by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/585
* fix 3d joints inconsistencies by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/587


**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.8.38...v0.8.39

## v0.8.38

## What's Changed
* remove need for api-custom for non nightly build by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/571
* fix for active callback not being called at right time by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/573
* compute transform orthonormalized from parent, similar to how Godot does by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/574
* Change AccelerationBased springs to ForceBased by @Schnorg in https://github.com/appsinacup/godot-rapier-physics/pull/577
* fix to use correct flags 3d for fluid3d by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/578
* use btreemap for stuff we serialize so order is maintinaed. Even though these are hashmaps, without order its harder to diff. by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/581
* use salva from dimforge by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/582


**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.8.37...v0.8.38

## v0.8.37

## What's Changed
* Cross platform determinism tests by @RaphaelLEMAS in https://github.com/appsinacup/godot-rapier-physics/pull/561
* enhanced-determinism feature does not guarantee cross-platform determinism for 3D by @RaphaelLEMAS in https://github.com/appsinacup/godot-rapier-physics/pull/564
* use native quaternion manipulation instead of manually doing it by @RaphaelLEMAS in https://github.com/appsinacup/godot-rapier-physics/pull/565
* Remove default features also so it's less confusing. by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/566
* Possible fixes to crash on reload of server  by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/567
* Fix crash by cloning list so it doesn't clash while iterating by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/569


**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.8.36...v0.8.37

## v0.8.36

- Update to Godot 4.7 by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/560
- Add rlib so it can be used as dependency directly.

## v0.8.35

## What's Changed

- Fix 2D cross platform determinism by @RaphaelLEMAS in https://github.com/appsinacup/godot-rapier-physics/pull/559

## v0.8.34

## What's Changed
- Fix PinJoint2D softness to match Godot by @Schnorg in https://github.com/appsinacup/godot-rapier-physics/pull/555
- fix state manager cache state crash on Mac ARM by @RaphaelLEMAS in https://github.com/appsinacup/godot-rapier-physics/pull/557


**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.8.33...v0.8.34

## v0.8.33

## What's Changed
* update to godot rust 0.5.3 by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/537
* implement get closest point. Use project_point by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/542
* change from ColliderHandle to (other_collider, this_area_collider) by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/544
* fix for leak by using for class static by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/552
* Fix 2D contacts and shape cast queries by @Kyzzsa in https://github.com/appsinacup/godot-rapier-physics/pull/553
* fix replace not overriding linear and angular damping and stationary character body by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/554

## New Contributors
* @Kyzzsa made their first contribution in https://github.com/appsinacup/godot-rapier-physics/pull/553

## v0.8.32

## What's Changed
* fix freeze mode by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/527
* Fix Issues with 3D Joints by @Schnorg in https://github.com/appsinacup/godot-rapier-physics/pull/528


**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.8.31...v0.8.32

## v0.8.31

## What's Changed
* Implement state integrate forces and fix space override by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/526


**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.8.30...v0.8.31

## v0.8.30 - May 8

## What's Changed
* Fix area2D monitorable preventing monitoring by @jauwnio in https://github.com/appsinacup/godot-rapier-physics/pull/515
* Fix pickable inspector property having no function by @jauwnio in https://github.com/appsinacup/godot-rapier-physics/pull/517
* Add motor position targeting and fix HingeJoint3D axis bug by @Schnorg in https://github.com/appsinacup/godot-rapier-physics/pull/520
* Add experimental-threads to all by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/521
* Fix Joint3D poses, 6DOF joint motor pos & limits by @Schnorg in https://github.com/appsinacup/godot-rapier-physics/pull/523
* create polyglon using convex hull as fallback by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/522
* dont error on stale removed event by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/524

## New Contributors
* @jauwnio made their first contribution in https://github.com/appsinacup/godot-rapier-physics/pull/515
* @Schnorg made their first contribution in https://github.com/appsinacup/godot-rapier-physics/pull/520

**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.8.29...v0.8.30

## v0.8.29 - Apr 15

- Update to latest rapier and parry.

## v0.8.28 - Mar 27

- Saved State Congruence by @dog-molecule in https://github.com/appsinacup/godot-rapier-physics/pull/499

## v0.8.27 - Mar 19

- Fix crash on startup by upgrading to latest godot-rust.

## v0.8.26 - Mar 13

* Update to latest godot-rust version by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/474
* use pinned nightly version. by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/477
* Fix skew changing after collision by @LeaoLuciano in https://github.com/appsinacup/godot-rapier-physics/pull/473
* Fix length unit precision by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/483
* Fix godot rust get space state error by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/482
* Fix center of mass not being used correctly for forces applied at points by @Ardot66 in https://github.com/appsinacup/godot-rapier-physics/pull/487

## v0.8.25 - Feb 13

* Update to latest gdext.
* Update to Godot 4.6

## v0.8.24 - Nov 24

## What's Changed
* Fix: Generic6DOFJoint does not allow for translation only rotation by @Stefan-5422 in https://github.com/appsinacup/godot-rapier-physics/pull/458
* Fix fluid effects not working.


**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.8.23...nightly

## v0.8.23 - Nov 16

## What's Changed
* Add multibody_joints in code by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/448
* add soft ccd and presets and rapier 2d extra nodes(wip) - 1/2 by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/449
* Add extra 3d rapier nodes by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/451
* Implement multibody joints by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/452
* Fix 3d constants by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/453
* update fluid debug draw wip by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/455


**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.8.22...nightly

## v0.8.22 - Nov 12

## What's Changed
* Add joint softness finally by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/439
* update hashbrown. Also add threadcount. by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/442
* Fluid: Implement get_particle_in_circle/sphere and Salva Particle Logic Refactors by @iLLsen in https://github.com/appsinacup/godot-rapier-physics/pull/440
* Add stuck logic to the chracter controller by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/443
* fix character bodies not using excepted bodies by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/444
* fix ccd not setting after shape recreate by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/445
* always send 1 collision, even if predictive contact by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/446
* small fix to cast motion by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/447


**Full Changelog**: https://github.com/appsinacup/godot-rapier-physics/compare/v0.8.21...nightly

## v0.8.21 - Nov 8

## What's New?
* fix sleeping not working by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/434
* Fix character controller by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/436

## v0.8.20 - Nov 7

## What's Changed
* Fix fluid2d mask and layer by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/426
* Fluid get particle in aabb by @iLLsen in https://github.com/appsinacup/godot-rapier-physics/pull/429
* re-enable web builds and linux 32 bit builds by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/430
* fix joint scale for 2d by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/431

## New Contributors
* @iLLsen made their first contribution in https://github.com/appsinacup/godot-rapier-physics/pull/429

## v0.8.19 - Nov 4

## What's Changed
* re-enable parallel feature by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/421
* Fix groove joint from @legendofa by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/422
* Update to use yarwin/gdext by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/425
* fix joints axis to use basis correctly by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/423

## v0.8.18 - Nov 2

## What's Changed
* fix contact force not set for static bodies by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/417
* Predictive pruning threshold by @dog-molecule in https://github.com/appsinacup/godot-rapier-physics/pull/418
* Canvas layer parentage fix by @dog-molecule in https://github.com/appsinacup/godot-rapier-physics/pull/420
* update to latest rust and use simd-nightly by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/419

## v0.8.17 - Nov 1

## What's Changed
* Predictive contact culling by @dog-molecule in https://github.com/appsinacup/godot-rapier-physics/pull/412
* Fix calls to create_shape by @dog-molecule in https://github.com/appsinacup/godot-rapier-physics/pull/413
* fix fluid tool level error by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/414
* add 6dof by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/415
* Corrects normal directions for concave polygon 3D collision shapes by @dog-molecule in https://github.com/appsinacup/godot-rapier-physics/pull/416

## v0.8.16 - Oct 29

## What's Changed
* Rough sketch of some potential shape collision implementations by @dog-molecule in https://github.com/appsinacup/godot-rapier-physics/pull/402
* Shape rotation contact fix by @dog-molecule in https://github.com/appsinacup/godot-rapier-physics/pull/405
* Shapecast unsafe time fix by @dog-molecule in https://github.com/appsinacup/godot-rapier-physics/pull/406
* call set collision events enabled in init collider also by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/408
* disable custom api for local builds. by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/409
* run lint and format on ci/cd by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/410

## v0.8.15 - Oct 25

## What's Changed
* Remove "shape not found!" error by @dog-molecule in https://github.com/appsinacup/godot-rapier-physics/pull/400
* change the entrypoint to be different between 2d and 3d by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/399


## v0.8.14 - Oct 20

### What's Changed
* Fix: Android 16KB page alignment for Play Store compliance by @akj-07 in https://github.com/appsinacup/godot-rapier-physics/pull/391
* Implements a fix to allow setting ConcavePolygonShape2Ds with empty point data by @dog-molecule in https://github.com/appsinacup/godot-rapier-physics/pull/393
* Stationary shapecast detection fix by @dog-molecule in https://github.com/appsinacup/godot-rapier-physics/pull/395

### New Contributors
* @akj-07 made their first contribution in https://github.com/appsinacup/godot-rapier-physics/pull/391
* @dog-molecule made their first contribution in https://github.com/appsinacup/godot-rapier-physics/pull/393

## v0.8.13 - Oct 4

- Update to latest gdext,rapier,rust,etc by @Ughuuu
- Add dominance feature by @LeaoLuciano
- Add support for direct PhysicsServer API access by @Person-of-Hourai
- fix typo in agular damping mode by @Ughuuu
- add missing platforms for linux by @Ughuuu
- add liquid layer and mask by @Ughuuu

## v0.8.12 - May 21

- Update ios dylib version by @OceanBreezeGames
- use the android arm 32 bit one by @Ughuuu
- use latest version of engine by @Ughuuu

## v0.8.11

- fix build for missing platforms by @Ughuuu
- Fix owner leak in destroy_shape() by @Chubercik
- Rpath change in actions WIP 1/2 by @OceanBreezeGames

## v0.8.10

- fix characterbody one way dir bug by @Ughuuu
- Allow circles to have 0 radius by @Ughuuu
- fix liquid phantom collisions by @Ughuuu
- Fix shape contact when velocity is 0 by @Ughuuu

## v0.8.9

* Fix web builds. Double builds part 1 impl by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/282
* fix layer and mask reseting friction by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/294
* build static libs too. by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/295
* Fix signal enter bug by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/299
* move static after dynamic signing by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/301
* fix removed collider event not triggering by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/304
* Update godot source file references by @emmanuel-ferdman in https://github.com/appsinacup/godot-rapier-physics/pull/305
* Don't run mac signing on pr's by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/312
* Implement basic sliding joint 3D by @Stefan-5422 in https://github.com/appsinacup/godot-rapier-physics/pull/311
* Update to latest gdext by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/306


## v0.8.8

- Fix points getting removed and empty points warning.

## v0.8.7

- Update state reload test. Also add gdlint to ghactions step.
- Fix crash in get_contact
- Fix point warning and raycast slowdown
- Fix shapecast at start not being detected
- Fix case where contacts are missed
- Finally implement unsafe fraction for all. 

## v0.8.6

- Fix rapier math name clash.
- Fix shape disable not updating.

## v0.8.5

- Remove some references to RID internally and use uid instead. Also fix Area issue. by @Ughuuu in #243
- Add deterministic base function. Fix freeze mode. Fix missing events/collisions. by @Ughuuu in #258
- Add integration tests from godot physics tests. Fix inertia issue again. by @Ughuuu in #259
- Fix missing internal rids

## v0.8.4

- add space_step and space_flush_queries by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/241

## v0.8.3

- re-add ghost collision but disabled by default
- fix world boundary shape distance

## v0.8.2

* Update README.md with limitations by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/229
* Fix apply impulse not waking up body. Also remove dynamic dispatch. by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/233
* fix inertia not being calculated correctly. by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/235
* fix character body one way direction by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/237
* BREAKING: Removing 2d ghost collision fix until new one is implemented in parry. The current one was causing too much instability.

## v0.8.1

* add get remaining times for fluid by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/204
* Remove ghost collision from modify collision. Try to fix web builds. Fix one way direction for rigidbodies. by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/208
* Automatic updates. Fix ios binary name. by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/228

## v0.8.0

* Enable no threads builds by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/202
* BREAKING: Only supports 4.3 moving on.

## v0.7.27

* Add functions to get objects positions in bulk by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/188
* Fix teleport ruining mass properties by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/190
* fix set_pos_and_velocity of fluid by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/196
* Fix area not detected issue by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/197
* add experimental threads for now to fix wrong thread access by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/198
* add stub functions by @Ughuuu in https://github.com/appsinacup/godot-rapier-physics/pull/199

## v0.7.26

- Fix areas removed issue by [@Ughuuu](https://github.com/Ughuuu) in [#187](https://github.com/appsinacup/godot-rapier-physics/pull/187)

## v0.7.25

- Fixed Ghost collision by [@Ughuuu](https://github.com/Ughuuu) in [#184](https://github.com/appsinacup/godot-rapier-physics/pull/184)

## v0.7.24

- Migrate to latest gdext. Also fix body notification issue. by [@Ughuuu](https://github.com/Ughuuu) in [#179](https://github.com/appsinacup/godot-rapier-physics/pull/179)
- fix segment shape by [@Ughuuu](https://github.com/Ughuuu) in [#182](https://github.com/appsinacup/godot-rapier-physics/pull/182)
- Fix static body constant velocity to not cumulate by [@Ughuuu](https://github.com/Ughuuu) in [#183](https://github.com/appsinacup/godot-rapier-physics/pull/183)

## v0.7.23

- Fix area mask/layer issue by [@Ughuuu](https://github.com/Ughuuu) in [#175](https://github.com/appsinacup/godot-rapier-physics/pull/175)
- Fix joints not waking up bodies by [@Ughuuu](https://github.com/Ughuuu) in [#176](https://github.com/appsinacup/godot-rapier-physics/pull/176)

## v0.7.22

- Fix touchscreen issue by [@Ughuuu](https://github.com/Ughuuu) in [#173](https://github.com/appsinacup/godot-rapier-physics/pull/173)


## v0.7.21

- Parry convergence issues custom branch. by [@Ughuuu](https://github.com/Ughuuu) in [#168](https://github.com/appsinacup/godot-rapier-physics/pull/168)
- Fix area event issues by [@Ughuuu](https://github.com/Ughuuu) in [#172](https://github.com/appsinacup/godot-rapier-physics/pull/172)

## v0.7.20

* fix linear/angular damp by [@Ughuuu](https://github.com/Ughuuu) in [#167](https://github.com/appsinacup/godot-rapier-physics/pull/167)
* Update fluid faucet demo. Also add windows arm64 builds by [@Ughuuu](https://github.com/Ughuuu) in [#165](https://github.com/appsinacup/godot-rapier-physics/pull/165)
* Move to impl class fluid so code is shared by [@Ughuuu](https://github.com/Ughuuu) in [#163](https://github.com/appsinacup/godot-rapier-physics/pull/163)

## v0.7.19

* Update to newest gdext. Remove warnings by [@Ughuuu](https://github.com/Ughuuu) in [#161](https://github.com/appsinacup/godot-rapier-physics/pull/161)
* Liquid nice to have features by [@Ughuuu](https://github.com/Ughuuu) in [#160](https://github.com/appsinacup/godot-rapier-physics/pull/160)
* Liquids impl by [@Ughuuu](https://github.com/Ughuuu) in [#159](https://github.com/appsinacup/godot-rapier-physics/pull/159)

## v0.7.18

* trimesh scaling by [@Ughuuu](https://github.com/Ughuuu) in [#157](https://github.com/appsinacup/godot-rapier-physics/pull/157)


## v0.7.17

* fix 3d concave shape to use multiple of 3 faces by [@Ughuuu](https://github.com/Ughuuu) in [#156](https://github.com/appsinacup/godot-rapier-physics/pull/156)

## v0.7.16

* fix concave shapes for 2d. by [@Ughuuu](https://github.com/Ughuuu) in [#155](https://github.com/appsinacup/godot-rapier-physics/pull/155)

## v0.7.15

* Fix bodies filter method by [@Ughuuu](https://github.com/Ughuuu) in [#152](https://github.com/appsinacup/godot-rapier-physics/pull/152)

## v0.7.13

* Add heightmap and concave shape to 3d. by [@Ughuuu](https://github.com/Ughuuu) in [#148](https://github.com/appsinacup/godot-rapier-physics/pull/148)

## v0.7.12

* Fix area bug crash by [@Ughuuu](https://github.com/Ughuuu) in [#146](https://github.com/appsinacup/godot-rapier-physics/pull/146)
* Add pin joint 3d and character body 3d(initial support) by [@Ughuuu](https://github.com/Ughuuu) in [#124](https://github.com/appsinacup/godot-rapier-physics/pull/124)

## v0.7.11

* update docs by [@Ughuuu](https://github.com/Ughuuu) in [#143](https://github.com/appsinacup/godot-rapier-physics/pull/143)
* use latest emscripten 3.1.62 by [@Ughuuu](https://github.com/Ughuuu) in [#145](https://github.com/appsinacup/godot-rapier-physics/pull/145)
* Re-enable android build - helped by bigmac by [@Ughuuu](https://github.com/Ughuuu) in [#144](https://github.com/appsinacup/godot-rapier-physics/pull/144)

## v0.7.10

* Add missing cylinder shape for 3d by [@Ughuuu](https://github.com/Ughuuu) in [#137](https://github.com/appsinacup/godot-rapier-physics/pull/137)
* Update readme and disable parallel builds by [@Ughuuu](https://github.com/Ughuuu) in [#140](https://github.com/appsinacup/godot-rapier-physics/pull/140)

## v0.7.9

* improve performance by storing gd pointer by [@Ughuuu](https://github.com/Ughuuu) in [#136](https://github.com/appsinacup/godot-rapier-physics/pull/136)

## v0.7.8

* fix determinism locally by deleting whole state if physics world is empty by [@Ughuuu](https://github.com/Ughuuu) in [#135](https://github.com/appsinacup/godot-rapier-physics/pull/135)

## v0.7.7

* Fix shapes translated not having correct center of mass and inertia by [@Ughuuu](https://github.com/Ughuuu) in [#133](https://github.com/appsinacup/godot-rapier-physics/pull/133)

## v0.7.6

* Fix shape scale issue and extra contacts reported. Also update rigidbodies to use collision groups by [@Ughuuu](https://github.com/Ughuuu) in [#128](https://github.com/appsinacup/godot-rapier-physics/pull/128)
* Add enchanced determinism flag for math by [@Ughuuu](https://github.com/Ughuuu) in [#132](https://github.com/appsinacup/godot-rapier-physics/pull/132)

## v0.7.5

* fix raycast not sorting results by [@Ughuuu](https://github.com/Ughuuu) in [#125](https://github.com/appsinacup/godot-rapier-physics/pull/125)

## v0.7.4

* Fix order of results from shape result by [@Ughuuu](https://github.com/Ughuuu) in [#120](https://github.com/appsinacup/godot-rapier-physics/pull/120)
* Fix windows build with missing symbols by [@Ughuuu](https://github.com/Ughuuu) in [#121](https://github.com/appsinacup/godot-rapier-physics/pull/121)

## v0.7.3

* Fix ray crash issue by [@Ughuuu](https://github.com/Ughuuu) in [#119](https://github.com/appsinacup/godot-rapier-physics/pull/119)

## v0.7.2

* Fix not destroying objects by [@Ughuuu](https://github.com/Ughuuu) in [#115](https://github.com/appsinacup/godot-rapier-physics/pull/115)
* Fix borrow issues for joints by [@Ughuuu](https://github.com/Ughuuu) in [#116](https://github.com/appsinacup/godot-rapier-physics/pull/116)
* Small update for areas. Also look into reenabling character body. Also small fix for shapes removed. by [@Ughuuu](https://github.com/Ughuuu) in [#118](https://github.com/appsinacup/godot-rapier-physics/pull/118)

## v0.7.1

* add logo for 2d and 3d by [@Ughuuu](https://github.com/Ughuuu) in [#108](https://github.com/appsinacup/godot-rapier-physics/pull/108)
update logos again by [@Ughuuu](https://github.com/Ughuuu) in [#109](https://github.com/appsinacup/godot-rapier-physics/pull/109)
* update data holder to not be global by [@Ughuuu](https://github.com/Ughuuu) in [#110](https://github.com/appsinacup/godot-rapier-physics/pull/110)
* Re enable web build by [@Ughuuu](https://github.com/Ughuuu) in [#114](https://github.com/appsinacup/godot-rapier-physics/pull/114)

## v0.7.0

* NOTE - this release happens after a big release from c++ to rust. Expect it to be in an alpha state.

* Remove error message when body/area already monitored. by [@Ughuuu](https://github.com/Ughuuu) in [#100](https://github.com/appsinacup/godot-rapier-physics/pull/100)
* Migrate to gdext by [@Ughuuu](https://github.com/Ughuuu) in [#84](https://github.com/appsinacup/godot-rapier-physics/pull/84)
