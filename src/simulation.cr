module Garnet::Physics::Scene
  # Authored body: kind, initial physics-space pose and collider shapes in meters.
  #
  # With `Plugin` installed, adding this component creates a body, removing it
  # (or destroying the entity) removes the body, and replacing it with a
  # different description recreates the body on the next fixed step.
  struct BodyDescription < Garnet::Component
    getter kind : BodyKind
    # Initial position in meters.
    getter position : Vec2
    # Initial angle in radians.
    getter angle : Float32
    # Collider shapes in body space.
    getter parts : Array(Shape)

    def initialize(@kind : BodyKind, @position : Vec2, parts : Indexable(Shape), *, @angle : Float32 = 0_f32)
      @parts = parts.to_a.dup
    end

    # :ditto:
    def initialize(@kind : BodyKind, @position : Vec2, parts : Indexable(BoxShape), *, @angle : Float32 = 0_f32)
      @parts = parts.map(&.as(Shape)).to_a
    end

    # Creates the described body in *world*.
    def create(world : World) : Body
      world.compound(@kind, @parts, at: @position, angle: @angle)
    end
  end

  # Kinematic target translation in the parent's local scene units. Reapplied before each step.
  struct KinematicTarget < Garnet::Component
    getter position : Vec2

    def initialize(@position)
    end
  end

  # One-shot command: moves the entity's body to *position* (parent-local
  # scene units, like `KinematicTarget`) and *angle* (radians; `nil` keeps
  # the current angle) without sweeping.
  #
  # With `Plugin` installed the move applies as soon as the component is
  # added to a bound entity, and the entity's `Pose` is updated at once, so
  # code later in the frame sees the new position. A command added before
  # the body exists is applied by the next `"physics.step"`. The plugin
  # removes the component once applied.
  #
  # ```
  # puck << PS::Teleport.new(Vec2.new(320, 128), angle: 0)
  # ```
  struct Teleport < Garnet::Component
    getter position : Vec2
    getter angle : Float32?

    def initialize(@position : Vec2, *, angle : Number? = nil)
      @angle = angle.try(&.to_f32)
    end
  end

  # One-shot command: sets the body's linear velocity in parent-local scene
  # units per second. Applied and removed like `Teleport`.
  #
  # ```
  # puck << PS::SetVelocity.new(Vec2.new(64, -256))
  # ```
  struct SetVelocity < Garnet::Component
    getter linear : Vec2

    def initialize(@linear : Vec2)
    end
  end

  # Gives the subtree under this entity its own physics world, so it never
  # collides with bodies elsewhere, even at the same coordinates. Use one per
  # room or level that shares coordinates with others.
  #
  # Bodies from `BodyDescription`s under the root are created in its world
  # (created on first use with the plugin's timestep, substeps and *gravity*,
  # or the plugin's gravity). Inactive spaces are not stepped. Use
  # `plugin.physics(entity)` for queries. Removing the component (or
  # destroying the root) removes its bodies and closes the world. Add it
  # before, or together with, the subtree's bodies: bodies already created
  # elsewhere don't move.
  #
  # ```
  # cellar = world.spawn(PS::Space.new)
  # world.spawn(PS::BodyDescription.new(:static, Vec2.new(0, 10), [floor]), parent: cellar)
  # cellar.mut(PS::Space).active = false # park it
  # ```
  struct Space < Garnet::Component
    # Gravity in meters per second squared; `nil` uses the plugin's.
    getter gravity : Vec2?
    # Whether `"physics.step"` advances this world.
    getter? active : Bool

    def initialize(*, @gravity : Vec2? = nil, @active : Bool = true)
    end
  end

  # A raw transition with the entities bound to its bodies. Used by `Simulation`.
  record EntityContact, contact : Contact, first : Garnet::Entity?, second : Garnet::Entity?

  # Steps one world and publishes poses on direct children of one container.
  #
  # Prefer `Plugin`, which is world-wide, observer-driven and emits events.
  # A simulation writes `Scene::Components::Pose`.
  class Simulation
    private record Owned, description : BodyDescription, body : Body
    @owned = Hash(Garnet::Entity, Owned).new.compare_by_identity
    @bodies = Hash(Garnet::Entity, Body).new.compare_by_identity
    @entities = {} of Body => Garnet::Entity
    @contacts = [] of EntityContact
    @triggers = [] of EntityContact
    @registration : Garnet::Schedule::Registration?
    @closed = false

    def initialize(@container : Garnet::Entity, @world : World, @units_per_meter : Float32 = 1_f32)
      unless @units_per_meter.finite? && @units_per_meter > 0
        raise ArgumentError.new("Scene units per meter must be positive and finite")
      end
    end

    # Returns the body bound to *entity* at the last update.
    def body?(entity : Garnet::Entity) : Body?
      @bodies[entity]?
    end

    # Contact transitions of the last update.
    def contacts : Array(EntityContact)
      @contacts.dup
    end

    # Sensor transitions of the last update.
    def triggers : Array(EntityContact)
      @triggers.dup
    end

    # Reconciles bodies, steps once and writes poses. Returns the step's frame.
    def update : Frame
      raise Physics::Error.new("Physics simulation binding is closed") if @closed
      bodies = Hash(Garnet::Entity, Body).new.compare_by_identity
      entities = {} of Body => Garnet::Entity
      unless @container.dead?
        @container.children.each do |entity|
          next if entity.dead?
          next unless borrowed = entity[BodyBinding]?
          raise ArgumentError.new("Choose an authored or borrowed body") if entity[BodyDescription]?
          raise ArgumentError.new("Body already bound to another entity") if entities.has_key?(borrowed.body)
          @world.pose(borrowed.body) # Validate ownership and lifetime before stepping.
          bodies[entity] = borrowed.body
          entities[borrowed.body] = entity
        end
        @owned.each_value do |owned|
          raise ArgumentError.new("Cannot borrow a binding-owned body") if entities.has_key?(owned.body)
        end
        @container.children.each do |entity|
          next if entity.dead?
          next unless description = entity[BodyDescription]?
          body = owned_body(entity, description)
          bodies[entity] = body
          entities[body] = entity
        end
      end

      @owned.reject! do |entity, owned|
        retire = bodies[entity]? != owned.body
        @world.remove(owned.body) if retire
        retire
      end
      bodies.each do |entity, body|
        if target = entity[KinematicTarget]?
          p = target.position
          @world.kinematic_target(body, Vec2.new(p.x / @units_per_meter, p.y / @units_per_meter))
        end
      end
      frame = @world.step
      bodies.each { |entity, body| entity << Scene.local_pose(frame.pose(body), @units_per_meter) }
      transitions = @entities.merge(entities)
      @contacts = map(frame.contacts, transitions)
      @triggers = map(frame.triggers, transitions)
      @entities = entities
      @bodies = bodies
      frame
    end

    private def owned_body(entity, description) : Body
      previous = @owned[entity]?
      return previous.body if previous && previous.description == description
      body = description.create(@world)
      @world.remove(previous.body) if previous
      @owned[entity] = Owned.new(description, body)
      body
    end

    private def map(events, entities)
      events.compact_map do |event|
        first = entities[event.first]?
        second = entities[event.second]?
        EntityContact.new(event, first, second) if first || second
      end
    end

    # Registers one fixed-update callback, replacing any previous registration.
    def bind(schedule : Garnet::Schedule, order : Int32 = 0) : Garnet::Schedule::Registration
      raise Physics::Error.new("Physics simulation binding is closed") if @closed
      unless schedule.fixed_seconds == @world.timestep
        raise ArgumentError.new("Schedule and physics timesteps must match")
      end
      registration = schedule.add(:fixed_update, order) { update }
      @registration.try &.close
      @registration = registration
    end

    # Unregisters the callback and releases authored bodies on the solver owner.
    # Repeated calls have no effect; later `#update` and `#bind` calls raise
    # `Physics::Error`.
    def close : Nil
      @registration.try &.close
      @registration = nil
      @owned.each_value { |owned| @world.remove(owned.body) }
      @owned.clear
      @bodies.clear
      @entities.clear
      @contacts.clear
      @triggers.clear
      @closed = true
    end

    # Reports whether `#close` has run.
    def closed? : Bool
      @closed
    end
  end
end
