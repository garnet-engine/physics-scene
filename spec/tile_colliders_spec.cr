require "spec"
require "../src/garnet-physics-scene"

it "installs and removes static tile collision bodies" do
  graphics = Garnet::Graphics::Drawing.white
  tile = Garnet::Graphics::Tile.new(Garnet::Graphics::TextureRegion.new(graphics), solid: true)
  map = Garnet::Graphics::TileMap.new(2, 1, 16, 16, [[1, 1]], {1 => tile})
  world = Garnet::Physics::World.new
  colliders = Garnet::Physics::Scene::TileColliders.new(world, map, units_per_meter: 16_f32)
  body = colliders.bodies.first
  world.pose(body).position.x.should eq(1_f32)
  world.pose(body).position.y.should eq(0.5_f32)
  colliders.bodies.size.should eq(1)
  colliders.close
  expect_raises(Garnet::Physics::Error) { world.pose(body) }
ensure
  colliders.try &.close
  world.try &.close
end
