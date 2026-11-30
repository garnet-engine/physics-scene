require "garnet-physics"
require "garnet-scene"

module Garnet::Physics::Scene
  # Owns the static bodies created from a tile map’s solid bounds.
  #
  # *units_per_meter* converts map distances to meters before adding the
  # physics-space origin. Call `#close` while the world is still alive.
  class TileColliders
    @bodies = [] of Body
    @closed = false

    def initialize(@world : World, map : Garnet::Graphics::TileMap, *, units_per_meter : Float32 = 1_f32,
                   origin : Vec2 = Vec2.new(0_f32, 0_f32), category : Int = 1_u32, mask : Int = ALL_BITS)
      unless units_per_meter.finite? && units_per_meter > 0
        raise ArgumentError.new("Scene units per meter must be positive and finite")
      end
      begin
        map.solid_bounds.each do |x, y, width, height|
          center = Vec2.new(origin.x + (x + width * 0.5_f32) / units_per_meter,
            origin.y + (y + height * 0.5_f32) / units_per_meter)
          @bodies << @world.box(:static, center, width / units_per_meter, height / units_per_meter, category: category, mask: mask)
        end
      rescue ex
        close
        raise ex
      end
    end

    # The static bodies created for solid tiles.
    def bodies : Array(Body)
      @bodies.dup
    end

    # Removes every created body. Repeated calls have no effect.
    def close : Nil
      @closed = true
      until @bodies.empty?
        @world.remove(@bodies.last)
        @bodies.pop
      end
    end

    # Reports whether `#close` has run.
    def closed? : Bool
      @closed
    end
  end

  # Associates a scene entity with a body.
  #
  # With `Plugin` installed, the body's pose is written to the entity's
  # `Scene::Components::Pose` each fixed step. A binding added by the game
  # borrows the body; the plugin adds one for each `BodyDescription` and owns
  # that body.
  struct BodyBinding < Garnet::Component
    getter body : Body

    def initialize(@body)
    end
  end

  # Publishes *frame* poses on the container's direct children with a `BodyBinding`.
  #
  # DEPRECATED: Install `Plugin` instead. For compatibility this writes the
  # legacy `Scene::Components::Affine` slot, not `Pose`, so code that seeds
  # `Affine` keeps working.
  def self.sync(container : Garnet::Entity, frame : Frame, units_per_meter : Float32 = 1_f32)
    if !units_per_meter.finite? || units_per_meter <= 0
      raise ArgumentError.new("Scene units per meter must be positive and finite")
    end
    raise Error.new("Physics scene container is dead") if container.dead?
    updates = [] of Tuple(Garnet::Entity, Garnet::Scene::Components::Affine)
    container.children.each do |entity|
      next if entity.dead?
      if binding = entity[BodyBinding]?
        pose = frame.pose?(binding.body) || raise Error.new("No body pose in physics frame #{frame.tick}")
        updates << {entity, local_transform(pose, units_per_meter)}
      end
    end
    updates.each { |entity, transform| entity << transform }
  end

  # Converts a body pose to the legacy `Affine` slot. Prefer `.local_pose`.
  def self.local_transform(pose : Pose, scale : Float32)
    matrix = Garnet::Math::Mat4.identity.translate(pose.position.x * scale, pose.position.y * scale).rotate_z(pose.angle)
    Garnet::Scene::Components::Affine.new(matrix)
  end

  # Converts a body pose in meters to a `Scene::Components::Pose` in scene units.
  def self.local_pose(pose : Pose, scale : Float32) : Garnet::Scene::Components::Pose
    Garnet::Scene::Components::Pose.new(pose.position.x * scale, pose.position.y * scale, pose.angle)
  end
end

require "./simulation"
require "./plugin"
