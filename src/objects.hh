#pragma once

#include <stdint.h>
#include "math.hh"
#include "physics.hh"
#include "psyqo/vector.hh"

namespace objects {
   using namespace psyqo::fixed_point_literals;
   using namespace physics;
   
   struct ObjectId {
    uint8_t index;       
    uint8_t generation;  


   };

   struct Object {
      bool used = false;
      uint8_t generation = 0;
      psyqo::Vec2 pos={0.0_fp , 0.0_fp };



   };

   struct Spring {
      bool used = false;
      objects::ObjectId a = {}, b = {};
      psyqo::FixedPoint<> target = 0.0_fp;
      psyqo::FixedPoint<> stiffness = 0.0025_fp;
   };
};

namespace components {
   using namespace psyqo::fixed_point_literals;
   using namespace physics;

   enum class BodyType : uint8_t { Dynamic, Static };

   struct Body {   
      bool used = false;
      BodyType type = BodyType::Dynamic;
      psyqo::Vec2 vel = {0.0_fp ,0.0_fp };
      psyqo::FixedPoint<> gravity = kGravity;
      psyqo::FixedPoint<> invMass = 1;
      
      void integrate(psyqo::Vec2& pos, int substeps, bool gravityOn){
         vel.y += gravityOn ? gravity / (substeps * substeps) : psyqo::FixedPoint<>();
         pos += vel;
      }
   };

   enum class ShapeType : uint8_t { Circle, Line };

   struct CollisionShape {
      bool used = false;
      ShapeType shape = ShapeType::Circle;
      psyqo::FixedPoint<> restitution = 0.75_fp;
      psyqo::FixedPoint<> radius = 9.0_fp;
      psyqo::Vec2 pointB = {10.0_fp ,0.0_fp }; // Relative to object pos 
      psyqo::Vec2 dir = {1.0_fp, 0.0_fp};  // Set by addLineShape, from pointB
      psyqo::FixedPoint<> len = 0.0_fp;

   };


}