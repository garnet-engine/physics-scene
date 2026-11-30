require "spec"
require "../src/garnet-physics-scene"

it "publishes numbered physics poses into ordinary scene hierarchy" do
  world = Garnet::Physics::World.new(gravity: Garnet::Physics::Vec2.new(0_f32, 0_f32))
  begin
    root, child = Garnet::Entity.new, Garnet::Entity.new
    root << child
    root << Garnet::Scene::Components::Transform.new(x: 100_f32, y: 200_f32)
    child << Garnet::Graphics::Components::Sprite.new(Garnet::Graphics::TextureRegion.new(Garnet::Graphics::Drawing.white))
    body = world.box(Garnet::Physics::BodyKind::Dynamic, Garnet::Physics::Vec2.new(2_f32, 3_f32), 1_f32, 1_f32)
    child << Garnet::Physics::Scene::BodyBinding.new(body)
    frame = world.step
    Garnet::Physics::Scene.sync(root, frame, units_per_meter: 10_f32)
    drawing = Garnet::Scene.new.extract(root)
    draw = drawing[0].as(Garnet::Graphics::PrimitiveOp)
    draw.transform.transform(0_f32, 0_f32).should eq({120_f32, 230_f32})
    world.remove(body)
    expect_raises(Garnet::Physics::Error, "pose") { Garnet::Physics::Scene.sync(root, world.step) }
  ensure
    world.close
  end
end
