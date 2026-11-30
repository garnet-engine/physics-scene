require "spec"
require "../src/garnet-physics-scene"

private alias P = Garnet::Physics
private alias PS = Garnet::Physics::Scene
private alias PoseSlot = Garnet::Scene::Components::Pose

private def ball(at : P::Vec2, kind = P::BodyKind::Dynamic)
  PS::BodyDescription.new(kind, at, [P::CircleShape.new(0.5).as(P::Shape)])
end

private def translation(entity) : {Float32, Float32}
  matrix = entity[PoseSlot].matrix
  {matrix[0, 3], matrix[1, 3]}
end

describe Garnet::Physics::Scene::Plugin do
  it "creates and removes bodies from description components and writes the Pose slot" do
    world = Garnet::World.new
    plugin = world.add_plugin(PS::Plugin.new(units_per_meter: 10))
    physics = world.resource(P::World)
    physics.should be(plugin.physics)
    root = world.create
    entity = world.spawn(ball(P::Vec2.new(1_f32, 0_f32)), Garnet::Scene::Components::Transform.new(x: 3_f32), parent: root)
    body = plugin.body?(entity).not_nil!
    plugin.owns?(body).should be_true
    plugin.entity?(body).should be(entity)
    entity[PS::BodyBinding].body.should eq(body)
    translation(entity).should eq({10_f32, 0_f32})

    world.frame(1_f32 / 60)
    translation(entity)[1].should be > 0_f32
    Garnet::Scene.new.world_transform(entity).transform(0_f32, 0_f32)[0].should be_close(13_f32, 1e-4_f32)
    world.schedule.systems.map(&.name).should contain("physics.step")

    entity.delete(PS::BodyDescription)
    world.frame(0_f32)
    physics.includes?(body).should be_false
    entity[PS::BodyBinding]?.should be_nil
    plugin.body?(entity).should be_nil

    other = world.spawn(ball(P::Vec2.zero))
    other_body = plugin.body?(other).not_nil!
    world.destroy(other)
    world.frame(0_f32)
    physics.includes?(other_body).should be_false
    world.close
    physics.closed?.should be_true
  end

  it "recreates a body when its description changes and borrows game-owned bodies" do
    world = Garnet::World.new
    plugin = world.add_plugin(PS::Plugin.new(gravity: P::Vec2.zero))
    physics = plugin.physics
    entity = world.spawn(ball(P::Vec2.zero))
    first = plugin.body?(entity).not_nil!
    entity << ball(P::Vec2.new(5_f32, 0_f32), P::BodyKind::Static)
    world.frame(1_f32 / 60)
    second = plugin.body?(entity).not_nil!
    second.should_not eq(first)
    physics.includes?(first).should be_false
    physics.position(second).x.should eq(5_f32)
    translation(entity)[0].should eq(5_f32)

    manual = physics.box(:static, half: P::Vec2.new(1_f32, 1_f32), at: P::Vec2.new(-3_f32, 0_f32))
    floor = world.spawn(PS::BodyBinding.new(manual))
    plugin.entity?(manual).should be(floor)
    plugin.owns?(manual).should be_false
    world.destroy(floor)
    world.frame(0_f32)
    physics.includes?(manual).should be_true
    expect_raises(P::Error, "both") { world.spawn(PS::BodyBinding.new(manual), ball(P::Vec2.zero)) }
    world.close
  end

  it "steps in FixedUpdate and emits entity contact and trigger events" do
    world = Garnet::World.new
    world.add_plugin(PS::Plugin.new)
    floor = world.spawn(PS::BodyDescription.new(:static, P::Vec2.new(0_f32, 2_f32), [P::BoxShape.half(P::Vec2.new(5_f32, 0.5_f32)).as(P::Shape)]))
    zone = world.spawn(PS::BodyDescription.new(:static, P::Vec2.new(0_f32, -0.5_f32), [P::CircleShape.new(0.2, sensor: true).as(P::Shape)]))
    falling = world.spawn(ball(P::Vec2.new(0_f32, -2_f32)))
    began = [] of PS::ContactBegan
    entered = [] of PS::TriggerEntered
    exited = [] of PS::TriggerExited
    world.schedule.add(:update, name: "test.collect") do |w, _|
      w.events(PS::ContactBegan) { |event| began << event }
      w.events(PS::TriggerEntered) { |event| entered << event }
      w.events(PS::TriggerExited) { |event| exited << event }
    end
    90.times { world.frame(1_f32 / 60) }
    began.any? { |event| event.involves?(floor) && event.other(floor).same?(falling) }.should be_true
    entered.map { |event| {event.sensor, event.visitor} }.should contain({zone, falling})
    exited.map { |event| {event.sensor, event.visitor} }.should contain({zone, falling})

    ended = [] of PS::ContactEnded
    world.schedule.add(:update, name: "test.ended") { |w, _| w.events(PS::ContactEnded) { |event| ended << event } }
    world.destroy(falling)
    world.frame(1_f32 / 60)
    ended.any? { |event| event.involves?(falling) && event.involves?(floor) }.should be_true
    world.close
  end

  it "drives kinematic targets in scene units and supports physics queries through the resource" do
    world = Garnet::World.new
    plugin = world.add_plugin(PS::Plugin.new(units_per_meter: 10, gravity: P::Vec2.zero))
    mover = world.spawn(PS::BodyDescription.new(:kinematic, P::Vec2.zero, [P::BoxShape.new(1, 1).as(P::Shape)]),
      PS::KinematicTarget.new(P::Vec2.new(0_f32, 5_f32)))
    2.times { world.frame(1_f32 / 60) }
    translation(mover)[1].should be_close(5_f32, 1e-4_f32)
    hit = world.resource(P::World).raycast(P::Vec2.new(-5_f32, 0.5_f32), P::Vec2.new(1_f32, 0_f32), 10).not_nil!
    plugin.entity?(hit.body).should be(mover)
    world.close
  end

  it "rejects a schedule whose fixed step differs from a borrowed world" do
    physics = P::World.new(timestep: 1_f32 / 30)
    world = Garnet::World.new
    expect_raises(P::Error, "timesteps") { world.add_plugin(PS::Plugin.new(physics)) }
    physics.close
  end

  it "adopts bodies that existed before the plugin was installed and keeps borrowed worlds open" do
    physics = P::World.new
    world = Garnet::World.new
    entity = world.spawn(ball(P::Vec2.zero))
    plugin = world.add_plugin(PS::Plugin.new(physics))
    body = plugin.body?(entity).not_nil!
    world.remove_plugin(PS::Plugin)
    physics.includes?(body).should be_false
    physics.closed?.should be_false
    world.resource?(P::World).should be_nil
    physics.close
  end

  it "runs a created world on world.jobs only when that pool is parallel" do
    world = Garnet::World.new
    pool = Garnet::Jobs.new(2)
    world.jobs = pool
    plugin = world.add_plugin(PS::Plugin.new)
    if pool.parallel?
      plugin.physics.jobs.should be(pool)
    else
      plugin.physics.jobs.should be_nil
    end
    world.spawn(ball(P::Vec2.zero))
    world.frame(1_f32 / 60)
    world.close
    pool.close

    serial = Garnet::World.new
    serial.jobs = Garnet::Jobs.new(2)
    serial.add_plugin(PS::Plugin.new(parallel: false)).physics.jobs.should be_nil
    serial.close
    serial.jobs.close
  end

  it "teleports bodies and sets velocities from command components" do
    world = Garnet::World.new
    plugin = world.add_plugin(PS::Plugin.new(units_per_meter: 10, gravity: P::Vec2.zero))
    physics = plugin.physics
    entity = world.spawn(ball(P::Vec2.new(1_f32, 0_f32)))
    body = plugin.body?(entity).not_nil!

    entity << PS::Teleport.new(P::Vec2.new(30_f32, 40_f32), angle: 0.5)
    # Applied at once: the physics pose and the Pose slot both moved.
    physics.pose(body).position.should eq(P::Vec2.new(3_f32, 4_f32))
    physics.pose(body).angle.should be_close(0.5_f32, 1e-2_f32)
    translation(entity).should eq({30_f32, 40_f32})
    entity[PS::Teleport]?.should be_nil

    entity << PS::Teleport.new(P::Vec2.new(50_f32, 40_f32))
    physics.pose(body).angle.should be_close(0.5_f32, 1e-2_f32)

    entity << PS::SetVelocity.new(P::Vec2.new(60_f32, 0_f32))
    entity[PS::SetVelocity]?.should be_nil
    world.frame(1_f32 / 60)
    physics.pose(body).position.x.should be_close(5.1_f32, 1e-3_f32)
    translation(entity)[0].should be_close(51_f32, 1e-2_f32)

    # A command queued during a query applies when the query ends.
    world.query(PS::BodyBinding) { |bound, _| bound << PS::SetVelocity.new(P::Vec2.zero) }
    world.frame(1_f32 / 60)
    world.frame(1_f32 / 60)
    physics.pose(body).position.x.should be_close(5.1_f32, 1e-2_f32)
    world.close
  end

  it "applies commands added before the body exists at the next step" do
    world = Garnet::World.new
    plugin = world.add_plugin(PS::Plugin.new(gravity: P::Vec2.zero))
    entity = Garnet::Entity.new
    entity << PS::Teleport.new(P::Vec2.new(7_f32, 0_f32))
    entity << PS::SetVelocity.new(P::Vec2.new(0_f32, 60_f32))
    entity << ball(P::Vec2.zero)
    world.adopt(entity)
    world.frame(1_f32 / 60)
    body = plugin.body?(entity).not_nil!
    pose = plugin.physics.pose(body)
    pose.position.x.should eq(7_f32)
    pose.position.y.should be_close(1_f32, 1e-3_f32)
    entity[PS::Teleport]?.should be_nil
    entity[PS::SetVelocity]?.should be_nil
    world.close
  end

  it "simulates each Space subtree in its own world" do
    world = Garnet::World.new
    plugin = world.add_plugin(PS::Plugin.new)
    room = world.spawn(PS::Space.new)
    world.spawn(PS::BodyDescription.new(:static, P::Vec2.new(0_f32, 3_f32), [P::BoxShape.new(10, 1).as(P::Shape)]), parent: room)
    floating = world.spawn(PS::Space.new(gravity: P::Vec2.zero))
    drifter = world.spawn(ball(P::Vec2.zero), parent: floating)
    inside = world.spawn(ball(P::Vec2.zero), parent: room)
    outside = world.spawn(ball(P::Vec2.zero))

    room_world = plugin.physics(inside)
    room_world.should_not be(plugin.physics)
    plugin.space_root?(inside).should be(room)
    plugin.physics(outside).should be(plugin.physics)
    room_world.includes?(plugin.body?(inside).not_nil!).should be_true
    room_world.includes?(plugin.body?(outside).not_nil!).should be_false

    began = [] of PS::ContactBegan
    world.on_event(PS::ContactBegan) { |event| began << event }
    90.times { world.frame(1_f32 / 60) }
    room_world.pose(plugin.body?(inside).not_nil!).position.y.should be_close(2_f32, 0.05_f32)
    plugin.physics.pose(plugin.body?(outside).not_nil!).position.y.should be > 3_f32
    plugin.physics(drifter).pose(plugin.body?(drifter).not_nil!).position.should eq(P::Vec2.zero)
    began.any?(&.involves?(inside)).should be_true
    began.any?(&.involves?(outside)).should be_false

    inside << PS::Teleport.new(P::Vec2.new(4_f32, 0_f32), angle: 0)
    room_world.pose(plugin.body?(inside).not_nil!).position.x.should eq(4_f32)

    room.mut(PS::Space).active = false
    before = room_world.pose(plugin.body?(inside).not_nil!)
    10.times { world.frame(1_f32 / 60) }
    room_world.pose(plugin.body?(inside).not_nil!).should eq(before)

    world.destroy(room)
    world.frame(1_f32 / 60)
    room_world.closed?.should be_true
    world.close
    plugin.spaces.should be_empty
  end
end
