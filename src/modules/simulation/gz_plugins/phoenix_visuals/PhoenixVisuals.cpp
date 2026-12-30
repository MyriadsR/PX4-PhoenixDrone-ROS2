// The CAD pivots differ from the simulated actuator pivots. Mirror rotations
// onto base_link visuals only, without moving links, joints or collisions.
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Visual.hh>

#include <string>
#include <vector>

namespace phoenix
{
using namespace gz::sim;

class PhoenixVisuals final : public System, public ISystemConfigure,
	public ISystemConfigurePriority, public ISystemUpdate
{
public:
	// Follow the pose computed by physics this tick, including when the
	// model was included in the world before its systems were loaded.
	PriorityType ConfigurePriority() override { return kDefaultPriority + 1; }

	void Configure(const Entity &entity, const std::shared_ptr<const sdf::Element> &,
		       EntityComponentManager &ecm, EventManager &) override
	{
		const Model model(entity);
		_base = model.LinkByName(ecm, "base_link");
		const Link body(_base);

		for (const std::string name : {"rotor_left", "rotor_right", "left_elevon", "right_elevon"}) {
			const auto link = model.LinkByName(ecm, name);
			const auto visual = body.VisualByName(ecm, name + "_visual");
			const auto *pose = ecm.Component<components::Pose>(visual);

			if (link == kNullEntity || !pose || !ecm.Component<components::Visual>(visual)) {
				gzerr << "PhoenixVisuals: missing actuator or visual for " << name << "\n";
				continue;
			}

			_parts.push_back({link, visual, pose->Data()});
		}
	}

	void Update(const UpdateInfo &info, EntityComponentManager &ecm) override
	{
		const auto *base = ecm.Component<components::Pose>(_base);

		if (info.paused || !base) {
			return;
		}

		const auto inv = base->Data().Rot().Inverse();

		for (const auto &part : _parts) {
			const auto *link = ecm.Component<components::Pose>(part.link);
			auto *visual = ecm.Component<components::Pose>(part.visual);

			if (!link || !visual) {
				continue;
			}

			// All four simulation links have identity rotation at zero.
			// The rest frame maps the joint axis to the actual CAD hinge.
			auto pose = part.rest;
			pose.Rot() = part.rest.Rot() * (inv * link->Data().Rot());

			if (visual->SetData(pose, [](const auto &a, const auto &b) { return a.Rot().Equal(b.Rot(), 1e-9); })) {
				ecm.SetChanged(part.visual, components::Pose::typeId, ComponentState::PeriodicChange);
			}
		}
	}

private:
	struct Part {
		Entity link;
		Entity visual;
		gz::math::Pose3d rest;
	};

	Entity _base{kNullEntity};
	std::vector<Part> _parts;
};
}

GZ_ADD_PLUGIN(phoenix::PhoenixVisuals, gz::sim::System,
	      gz::sim::ISystemConfigure, gz::sim::ISystemConfigurePriority, gz::sim::ISystemUpdate)
