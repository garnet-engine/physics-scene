require "spec"
require "../src/garnet-physics-scene"

alias BindingPhysics2 = Garnet::Physics
alias BindingScene2 = BindingPhysics2::Scene

it "runs authored and manual bodies through identical steps and retires only owned handles" do
  sim = BindingPhysics2::World.new
  manual = BindingPhysics2::World.new
  ecs = Garnet::World.new
  root = ecs.create
  actor = ecs.create(root)
  zone = ecs.create(root)
  v = BindingPhysics2::Vec2
  start = v.new(0_f32, 1_f32)
  part = BindingPhysics2::BoxShape.new(1_f32, 1_f32)
  actor << BindingScene2::BodyDescription.new(:dynamic, start, [part])
  sensor = sim.box(:static, start, 4_f32, 4_f32, sensor: true)
  manual.box(:static, start, 4_f32, 4_f32, sensor: true)
  unrelated = sim.box(:static, v.new(40_f32, 0_f32), 1_f32, 1_f32)
  manual.box(:static, v.new(40_f32, 0_f32), 1_f32, 1_f32)
  floor = sim.box(:static, v.new(0_f32, 3_f32), 8_f32, 1_f32)
  manual.box(:static, v.new(0_f32, 3_f32), 8_f32, 1_f32)
  body = manual.compound(:dynamic, start, [part])
  floor_node = ecs.create(root)
  floor_node << BindingScene2::BodyBinding.new(floor)
  zone << BindingScene2::BodyBinding.new(sensor)
  binding = BindingScene2::Simulation.new(root, sim, units_per_meter: 10_f32)
  frame = binding.update
  handle = binding.body?(actor).not_nil!
  manual.step
  frame.pose(handle).should eq(manual.pose(body))
  binding.triggers.map { |event| {event.first, event.second} }.should contain({zone, actor})
  first_registration = binding.bind(ecs.schedule)
  registration = binding.bind(ecs.schedule)
  first_registration.closed?.should be_true
  wrong_clock = Garnet::World.new(fixed_seconds: sim.timestep * 2).schedule
  expect_raises(ArgumentError, /timesteps/) { binding.bind(wrong_clock) }
  hit_floor = false
  90.times do
    ecs.schedule.advance(sim.timestep)
    hit_floor ||= binding.contacts.any? { |event| {event.first, event.second}.includes?(floor_node) && {event.first, event.second}.includes?(actor) }
    manual.step
    sim.pose(handle).should eq(manual.pose(body))
  end
  hit_floor.should be_true
  sim.pose(handle).position.y.should be > start.y
  registration.close
  sim.velocity(handle, v.new(0_f32, -1_f32))
  before = sim.pose(handle)
  ecs.schedule.advance(sim.timestep)
  sim.pose(handle).should eq(before)
  root.kill!
  binding.update.pose?(handle).should be_nil
  binding.triggers.any? do |event|
    event.first.same?(zone) && event.second.same?(actor) && event.contact.kind.end?
  end.should be_true
  sim.pose(sensor).position.should eq(start)
  sim.pose(unrelated).position.should eq(v.new(40_f32, 0_f32))
  registration = binding.bind(ecs.schedule)
  binding.close
  binding.close
  binding.closed?.should be_true
  registration.closed?.should be_true
  expect_raises(BindingPhysics2::Error, "binding is closed") { binding.update }
  expect_raises(BindingPhysics2::Error, "binding is closed") { binding.bind(ecs.schedule) }
  BindingPhysics2::Error.new.should be_a(Garnet::Error)
ensure
  sim.try &.close
  manual.try &.close
end

it "drives explicit parent-local translation targets in scene units" do
  sim = BindingPhysics2::World.new
  ecs = Garnet::World.new
  root = ecs.create
  node = ecs.create(root)
  v = BindingPhysics2::Vec2
  origin = v.new(0_f32, 0_f32)
  body = sim.box(:kinematic, origin, 1_f32, 1_f32)
  root << Garnet::Scene::Components::Transform.new(y: 20_f32)
  node << BindingScene2::BodyBinding.new(body)
  node << BindingScene2::KinematicTarget.new(v.new(0_f32, 5_f32))
  binding = BindingScene2::Simulation.new(root, sim, units_per_meter: 10_f32)
  2.times { binding.update }
  sim.pose(body).position.y.should be_close(0.5_f32, 1e-5)
  Garnet::Scene.new.world_transform(node).transform(0_f32, 0_f32)[1].should be_close(25_f32, 1e-5)
  binding.close
  sim.pose(body).position.y.should be_close(0.5_f32, 1e-5)
ensure
  sim.try &.close
end

it "rejects borrowing a binding-owned handle before it can be retired" do
  sim = BindingPhysics2::World.new
  ecs = Garnet::World.new
  root = ecs.create
  node = ecs.create(root)
  v = BindingPhysics2::Vec2
  origin = v.new(0_f32, 0_f32)
  part = BindingPhysics2::BoxShape.new(1_f32, 1_f32)
  node << BindingScene2::BodyDescription.new(:dynamic, origin, [part])
  binding = BindingScene2::Simulation.new(root, sim)
  binding.update
  body = binding.body?(node).not_nil!
  node.delete(BindingScene2::BodyDescription)
  node << BindingScene2::BodyBinding.new(body)
  expect_raises(ArgumentError, /owned/) { binding.update }
  sim.pose(body)
  replacement = sim.box(:static, origin, 1_f32, 1_f32)
  node << BindingScene2::BodyBinding.new(replacement)
  binding.update.pose?(body).should be_nil
  binding.close
  sim.pose(replacement).position.should eq(origin)
ensure
  sim.try &.close
end
