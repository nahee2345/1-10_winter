#!/usr/bin/env python3
"""Build only an instrumented Physics plugin against installed Harmonic libraries."""
import difflib, hashlib, os, subprocess, sys
from pathlib import Path
root=Path("results/contact_build").resolve()
root.mkdir(parents=True,exist_ok=True)
src=root/"upstream"
tag="gz-sim8_8.16.0"
def run(*args,**kw):return subprocess.run(args,check=True,**kw)
if not src.exists():
    run("git","clone","--depth","1","--filter=blob:none","--sparse","--branch",tag,"https://github.com/gazebosim/gz-sim.git",str(src))
    run("git","-C",str(src),"sparse-checkout","set","src/systems/physics")
commit=subprocess.check_output(["git","-C",str(src),"rev-parse","HEAD"],text=True).strip()
(root/"upstream_commit.txt").write_text(commit+"\n")
p=src/"src/systems/physics/Physics.cc"
if subprocess.check_output(["git","-C",str(src),"status","--porcelain"],text=True).strip():raise RuntimeError("dirty official source")
if commit!=subprocess.check_output(["git","-C",str(src),"rev-parse",tag+"^{commit}"],text=True).strip():raise RuntimeError("official tag mismatch")
for pkg,version in [("libgz-sim8","8.16.0"),("libgz-physics7","7.9.0")]:
    installed=subprocess.check_output(["dpkg-query","-W","-f=${Version}",pkg],text=True)
    if not installed.startswith(version+"-"):raise RuntimeError(pkg+" version mismatch: "+installed)
original=p.read_text()
s=original
def replace(a,b):
    global s
    if s.count(a)!=1:raise RuntimeError("Unexpected upstream source anchor: "+a)
    s=s.replace(a,b,1)
replace('#include "Physics.hh"','#include "Physics.hh"\n#include <fstream>\n#include <iomanip>\n#include <cstdlib>\n#include <cstdint>\n#include <cmath>\n')
# A thread-local record is scoped to one synchronous Physics::Update call.
anchor="void Physics::Update(const UpdateInfo &_info, EntityComponentManager &_ecm)"
replace(anchor,'''namespace {
struct WinterContactStep {
  uint64_t iteration=0;
  int64_t ns=0;
  uint64_t world=0, steppedWorld=0, worlds=0, raw=0, mapped=0, processed=0, missingExtra=0;
  bool active=false, supported=false, acquired=false, completed=false;
  std::string status="NOT_RUN";
  std::ostringstream points;
};
thread_local WinterContactStep winter;
void WinterWrite(){
  const char* file=std::getenv("WINTER_PHYSICS_AUDIT");
  const char* run=std::getenv("WINTER_RUN_ID");
  if(!file||!run)return;
  static thread_local std::ofstream out(file,std::ios::out|std::ios::app);
  if(!out){gzerr << "Physics audit write failed\\n";return;}
  out<<"STEP "<<run<<" "<<winter.iteration<<" "<<winter.ns<<" "
     <<winter.world<<" "<<winter.worlds<<" "<<winter.steppedWorld<<" "
     <<winter.supported<<" "<<winter.acquired<<" "<<winter.completed<<" "
     <<winter.raw<<" "<<winter.mapped<<" "<<winter.processed<<" "<<winter.status<<"\\n"
     <<winter.points.str()<<"END_STEP\\n";
  if(winter.iteration%100==0 || std::getenv("WINTER_FLUSH_EVERY_STEP"))out.flush();
  if(!out)gzerr << "Physics audit write failed\\n";
}
}
'''+anchor)
replace('  GZ_PROFILE("Physics::Update");','''  GZ_PROFILE("Physics::Update");
  winter=WinterContactStep{};
  winter.iteration=_info.iterations;
  winter.ns=std::chrono::duration_cast<std::chrono::nanoseconds>(_info.simTime).count();
  winter.active=!_info.paused && _info.dt>std::chrono::steady_clock::duration::zero();
''')
replace('    world.second->Step(*this->stepOutput, state, input);','''    world.second->Step(*this->stepOutput, state, input);
    if(winter.active){++winter.worlds;winter.steppedWorld=world.first;}''')
replace('    this->dataPtr->RemovePhysicsEntities(_ecm);\n  }\n}', '''    this->dataPtr->RemovePhysicsEntities(_ecm);
  }
  if(winter.active)WinterWrite();
}''')
start=s.index("void PhysicsPrivate::UpdateCollisions(EntityComponentManager &_ecm)")
end=s.index("void PhysicsPrivate::UpdateRayIntersections",start)
prefix,section,suffix=s[:start],s[start:end],s[end:]
s=section
replace('  GZ_PROFILE("PhysicsPrivate::UpdateCollisions");','''  GZ_PROFILE("PhysicsPrivate::UpdateCollisions");
  if(winter.active)winter.status="NO_CONTACT_REQUEST";''')
replace('  Entity worldEntity = _ecm.EntityByComponents(components::World());','''  Entity worldEntity = _ecm.EntityByComponents(components::World());
  if(winter.active){winter.world=worldEntity;winter.status="WORLD_UNAVAILABLE";}''')
replace('  auto worldCollisionFeature =','''  if(winter.active)winter.status="UNSUPPORTED";
  auto worldCollisionFeature =''')
replace('  auto allContacts = worldCollisionFeature->GetContactsFromLastStep();','''  if(winter.active){winter.supported=true;winter.status="ACQUISITION_INCOMPLETE";}
  auto allContacts = worldCollisionFeature->GetContactsFromLastStep();
  if(winter.active){winter.acquired=true;winter.raw=allContacts.size();winter.status="PROCESSING_INCOMPLETE";}''')
replace('    if (coll1Entity != kNullEntity && coll2Entity != kNullEntity)','''    if(winter.active){
      if(coll1Entity!=kNullEntity&&coll2Entity!=kNullEntity)++winter.mapped;
      winter.points<<std::setprecision(17)<<"POINT "<<coll1Entity<<" "<<coll2Entity<<" "
        <<contactPoint.point.x()<<" "<<contactPoint.point.y()<<" "<<contactPoint.point.z()<<" ";
      if(extraContactData){
        winter.points<<extraContactData->normal.x()<<" "<<extraContactData->normal.y()<<" "<<extraContactData->normal.z()<<" "
          <<extraContactData->force.x()<<" "<<extraContactData->force.y()<<" "<<extraContactData->force.z()<<" "<<extraContactData->depth;
      }else {++winter.missingExtra;winter.points<<"MISSING_EXTRA";}
      winter.points<<"\\n";
    }
    if (coll1Entity != kNullEntity && coll2Entity != kNullEntity)''')
replace('        const auto contactMapIt = entityContactMap.find(_collEntity1);','''        if(winter.active)++winter.processed;
        const auto contactMapIt = entityContactMap.find(_collEntity1);''')
replace('      });\n}\n\n//////////////////////////////////////////////////\n','''      });
  if(winter.active){
    winter.completed=true;
    winter.status=(winter.worlds==1&&winter.world==winter.steppedWorld&&winter.raw==winter.mapped&&winter.processed>0)?(winter.missingExtra?"MISSING_EXTRA":"COMPLETE"):"INVALID";
  }
}

//////////////////////////////////////////////////
''')
s=prefix+s+suffix
# Namespace declaration must precede PhysicsPrivate::Step definition and Update.
if s.index('thread_local WinterContactStep winter;')>s.index('PhysicsPrivate::Step(\n'):raise RuntimeError('instrumentation declaration order')
out=root/"Physics.cc"
out.write_text(s)
(root/"physics.patch").write_text("".join(difflib.unified_diff(original.splitlines(True),s.splitlines(True),fromfile="official/Physics.cc",tofile="instrumented/Physics.cc")))
(root/"source_hashes.txt").write_text(hashlib.sha256(original.encode()).hexdigest()+" official\n"+hashlib.sha256(s.encode()).hexdigest()+" instrumented\n")
# Only compile this translation unit; link installed libraries, never build full Gazebo.
cmake=root/"CMakeLists.txt"
cmake.write_text('''cmake_minimum_required(VERSION 3.22)
project(winter_contact_physics LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
find_package(gz-sim8 REQUIRED)
find_package(gz-physics7 REQUIRED)
find_package(gz-common5 REQUIRED COMPONENTS geospatial graphics profiler)
find_package(gz-plugin2 REQUIRED COMPONENTS register loader)
add_library(winter-contact-physics SHARED Physics.cc)
target_include_directories(winter-contact-physics PRIVATE upstream/src/systems/physics)
target_link_libraries(winter-contact-physics PRIVATE gz-sim8::gz-sim8 gz-physics7::gz-physics7 gz-common5::gz-common5 gz-common5::geospatial gz-common5::graphics gz-common5::profiler gz-plugin2::register gz-plugin2::loader)
''')
run("cmake","-S",str(root),"-B",str(root/"build"),"-DCMAKE_BUILD_TYPE=Release")
run("cmake","--build",str(root/"build"),"-j","2")
lib=root/"build/libwinter-contact-physics.so"
(root/"library_sha256.txt").write_text(hashlib.sha256(lib.read_bytes()).hexdigest()+" "+str(lib)+"\n")
print(lib)
