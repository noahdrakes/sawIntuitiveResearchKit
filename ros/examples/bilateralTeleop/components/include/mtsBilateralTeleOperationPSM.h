/* -*- Mode: C++; tab-width: 4; indent-tabs-mode: nil; c-basic-offset: 4 -*-    */
/* ex: set filetype=cpp softtabstop=4 shiftwidth=4 tabstop=4 cindent expandtab: */

/*
  Author(s):  Brendan Burkhart
  Created on: 2025-01-23

  (C) Copyright 2025 Johns Hopkins University (JHU), All Rights Reserved.

--- begin cisst license - do not edit ---

This software is provided "as is" under an open source license, with
no warranty.  The complete license can be found in license.txt and
http://www.cisst.org/cisst/license.txt.

--- end cisst license ---
*/

#ifndef _mtsBilateralTeleOperationPSM_h
#define _mtsBilateralTeleOperationPSM_h

#include <sawIntuitiveResearchKit/mtsTeleOperationPSM.h>

#include <cisstMultiTask/mtsInterfaceRequired.h>
#include <cisstMultiTask/mtsInterfaceProvided.h>

#include <cisstParameterTypes/prmForceCartesianGet.h>
#include <cisstParameterTypes/prmStateCartesian.h>
#include <cisstParameterTypes/prmStateJoint.h>

// CONFIG7: Jacobian/wrench types + pseudo-inverse, for ForceSource's
// disturbance-observer-based force estimation (see its declaration below)
#include <cisstVector/vctDynamicMatrixTypes.h>
#include <cisstVector/vctDynamicVectorTypes.h>
#include <cisstNumerical/nmrPInverse.h>

#include <memory>

#include <sawControllers/mtsPIDConfiguration.h>

#include "mtsContactDetector.h"

// Always include last
#include <sawIntuitiveResearchKitBilateralTeleopExport.h>

class CISST_EXPORT mtsBilateralTeleOperationPSM: public mtsTeleOperationPSM
{
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

public:
    mtsBilateralTeleOperationPSM(const std::string & componentName, const double periodInSeconds);
    mtsBilateralTeleOperationPSM(const mtsTaskPeriodicConstructorArg & arg);
    ~mtsBilateralTeleOperationPSM() {}

    void Configure(const Json::Value & jsonConfig) override;

    // switches m_teleop_mode (see its own comment below for the valid
    // values and what each does), and re-prints print_configuration_summary()
    // on every switch, not just at startup -- so it's always obvious in the
    // console which mode just took effect and whether the contact
    // detection model it depends on is actually loaded.
    void set_teleop_mode(const std::string & mode);

protected:
    class ForceSource {
    public:
        // CONFIG7: disturbance_error_state is owned by the enclosing
        // teleop (m_psm_pid_error_state/m_mtm_pid_error_state below) --
        // passed in here (rather than looked up by this ForceSource) since
        // ForceSource doesn't otherwise know which arm it belongs to. May
        // be nullptr (e.g. if PID_config isn't wired in the manager JSON);
        // sample() falls back to the raw measured_cf source in that case.
        void Configure(mtsBilateralTeleOperationPSM* teleop, const Json::Value & jsonConfig,
                        mtsFunctionRead* disturbance_error_state = nullptr);

        // samples measured_cf, applying set_cf_orientation_absolute (if
        // configured) the first time it becomes valid
        void sample();

        mtsFunctionRead measured_cf;
        prmForceCartesianGet m_measured_cf;

        // optional: when the source function is a "body/..." wrench, this
        // requests the arm re-express it in a fixed orientation instead of
        // the (rotating) tool-tip frame -- see set_cf_orientation_absolute
        // below and mtsIntuitiveResearchKitArm::body_set_cf_orientation_absolute
        bool body_cf_orientation_absolute = false;
        mtsFunctionWrite set_cf_orientation_absolute;
        bool m_orientation_absolute_applied = false;

        // ==================== CONFIG7 start ====================
        // Alternate force estimate: instead of raw measured joint effort
        // (what measured_cf above returns, computed inside
        // mtsIntuitiveResearchKitArm as pinv(Jacobian^T) * measured
        // effort), use each joint's disturbance-observer residual
        // ("error_state/measured_js" on PID's "Controller" interface --
        // see mtsPID.cpp's disturbance_state/disturbance computation)
        // instead, mapped through the exact same pinv(Jacobian^T). This is
        // the standard DOB-based reaction-torque/force estimate: the
        // residual approximates external/contact torque better than raw
        // effort, which also contains everything needed to produce the
        // commanded motion itself.
        //
        // Toggle at runtime via
        // mtsBilateralTeleOperationPSM::set_force_estimation_source() (same
        // ergonomics as set_teleop_mode -- no restart needed), or set a
        // startup default via this force source's "use_disturbance_torque"
        // JSON field.
        //
        // Known simplification vs. body/measured_cf: does NOT apply
        // mtsIntuitiveResearchKitArm's ActuatorToJointEffort coupling
        // transform (not accessible from here), so this is only exact for
        // joints without wrist coupling. Good enough for an A/B
        // force-estimation comparison; not meant to replace
        // body/measured_cf as the system-of-record.
        bool use_disturbance_torque = false;
        mtsFunctionRead jacobian;                           // this source's own "<prefix>/jacobian"
        mtsFunctionRead* disturbance_error_state = nullptr; // see Configure() above
        vctDoubleMat m_jacobian;
        prmStateJoint m_disturbance_js;
        nmrPInverseDynamicData m_jacobian_transpose_pinverse_data;

        // needed to replicate body_cf_orientation_absolute's rotation (see
        // mtsIntuitiveResearchKitArm.cpp's own body/measured_cf computation)
        // on this disturbance-based wrench -- without this, the DOB-based
        // wrench stays in the raw, rotating body frame even when
        // body_cf_orientation_absolute is set, unlike the raw-effort
        // measured_cf source above
        mtsFunctionRead measured_cp;
        prmPositionCartesianGet m_measured_cp;
        // ==================== CONFIG7 end ====================

        mtsBilateralTeleOperationPSM* teleop;
        std::string component_name;
        std::string provided_interface_name;
        std::string function_name;
    };

    class Arm {
    public:
        Arm(mtsBilateralTeleOperationPSM* teleop) : teleop(teleop) {}
        virtual ~Arm() {};

        virtual void populateInterface(mtsInterfaceRequired* interface);
        virtual void add_force_source(std::unique_ptr<ForceSource> source) { force_source = std::move(source); }

        // target_force_scale/current_force_scale multiply target's/this
        // arm's own force before they're combined into goal.Force(); used
        // to scale the PSM's own force contribution (beta) independently
        // of the MTM<->PSM position scale (alpha, i.e. "scale" above)
        virtual prmStateCartesian computeGoal(Arm* target, double scale,
                                              double target_force_scale = 1.0,
                                              double current_force_scale = 1.0);

        virtual vctFrm4x4& ClutchOrigin() = 0;

        virtual prmStateCartesian state();
        virtual void servo(prmStateCartesian goal);

        // CONFIG7: forwards to this arm's own force_source (no-op if one
        // wasn't configured) -- see
        // mtsBilateralTeleOperationPSM::set_force_estimation_source()
        void set_force_estimation_source(bool use_disturbance_torque)
        {
            if (force_source) {
                force_source->use_disturbance_torque = use_disturbance_torque;
            }
        }
        bool is_using_disturbance_torque() const
        {
            return force_source && force_source->use_disturbance_torque;
        }

        mtsFunctionRead measured_js;
        prmStateJoint m_measured_js;

    protected:
        mtsBilateralTeleOperationPSM* teleop;
        std::unique_ptr<ForceSource> force_source;

        mtsFunctionWrite servo_cs;
        mtsFunctionRead measured_cs;
    };

    class ArmMTM : public Arm {
    public:
        ArmMTM(mtsBilateralTeleOperationPSM* teleop) : Arm(teleop) {}
        ~ArmMTM() {}

        vctFrm4x4& ClutchOrigin() override;

        prmStateCartesian state() override;
        void servo(prmStateCartesian goal) override;

        mtsFunctionWrite servo_cp;
        prmPositionCartesianSet m_servo_cp;
    };

    class ArmPSM : public Arm {
    public:
        ArmPSM(mtsBilateralTeleOperationPSM* teleop) : Arm(teleop) {}
        ~ArmPSM() {}

        vctFrm4x4& ClutchOrigin() override;

        prmStateCartesian state() override;
        void servo(prmStateCartesian goal) override;

        mtsFunctionRead  measured_cp;
        mtsFunctionRead  measured_cv;
        prmPositionCartesianGet m_measured_cp;
        prmVelocityCartesianGet m_measured_cv;
    };

    ArmMTM mArmMTM;
    ArmPSM mArmPSM;

    // wrist torque is hardcoded off in RunCartesianTeleop() itself (not
    // gain-scaled from JSON) -- see the comment there
    double m_mtm_force_gain = 1;

    // beta: scales the PSM's own force in the combined F_mtm + beta*F_psm
    // term used for both arms' force goals (see RunCartesianTeleop)
    double m_psm_force_scale = 1.0;

    // contact detection: gates MTM force/position feedback on/off based on
    // an ONNX contact classifier. No base-class mode switching involved --
    // PSM is always driven by the bilateral control law; out of contact,
    // the MTM is simply released (see release_mtm) instead of being servoed.
    std::unique_ptr<mtsContactDetector> m_contact_detector;
    bool m_in_contact = true;
    // true whenever the MTM was released (out of contact) last cycle, so
    // RunCartesianTeleop can detect the re-engage edge and resync the
    // tracking anchor -- see the UpdateInitialState() call there
    bool m_mtm_was_released = false;

    // which of three ways the MTM's coupling is gated, runtime-settable via
    // set_teleop_mode for A/B testing (e.g. a user study) without editing
    // config or rebuilding:
    //   "bilateral"   -- always fully coupled, contact detection ignored,
    //                    the detector isn't even run
    //   "contact"     -- gated by m_in_contact from the ONNX contact
    //                    detector (the default); out of contact, falls
    //                    back entirely to the base class's own
    //                    RunCartesianTeleop() ("vanilla" teleop), after a
    //                    one-time release_mtm() at the exact transition
    //                    edge (see the out_of_contact checks in
    //                    RunCartesianTeleop() -- the base class replays
    //                    whatever wrench release_mtm() last set via
    //                    m_following_mtm_body_servo_cf, so without that
    //                    one-time zero it would keep applying a stale
    //                    nonzero wrench forever). This exact fallback was at
    //                    one point suspected of causing a torque
    //                    discontinuity (blamed on PSM's control law
    //                    switching between servo_cs and the base class's
    //                    servo_cp) and briefly dropped in favor of
    //                    release_mtm()-based zeroing -- reinstated after
    //                    finding the actual cause elsewhere: mtsPID's
    //                    disturbance observer only zeroes its OUTPUT when
    //                    use_disturbance_observer is off, but never resets
    //                    its internal disturbance_state -- so state left
    //                    over from whenever DO was last on gets reused,
    //                    stale, the next time DO turns back on, producing a
    //                    discontinuity that has nothing to do with which
    //                    PSM control law is active. "unilateral" (below)
    //                    now shares this exact fallback for that reason.
    //   "unilateral"  -- MTM is never coupled at all (position or force).
    //                    Same out-of-contact treatment as "contact" above --
    //                    one-time release_mtm() at the transition, then
    //                    the base class's own RunCartesianTeleop() the rest
    //                    of the time, unconditionally (out_of_contact is
    //                    always true for this mode). Previously kept on a
    //                    separate, always-on release_mtm() path instead of
    //                    sharing "contact"'s fallback, out of the same
    //                    (mistaken -- see "contact" above) discontinuity
    //                    concern; unified once the real cause (DO state,
    //                    not the fallback itself) was identified.
    std::string m_teleop_mode = "contact";

    // reads the *live* PID configuration (not the JSON file on disk, which
    // can be edited/reloaded independently and drift out of sync with
    // what's actually running) -- connects directly to each arm's own PID
    // component's "Controller" interface (component name "<arm>_PID", e.g.
    // "PSM2_PID"), separate from and not wired automatically the way the
    // "PSM"/"MTM" Arm interfaces above are, so it needs an explicit
    // connection in the manager JSON (manager-MTMR-PSM2-bilateral-ros.json).
    // See print_configuration_summary(). MTS_OPTIONAL: printed as "not
    // connected" rather than failing if the manager config doesn't wire
    // these up (e.g. an older manager JSON that predates this).
    mtsFunctionRead m_psm_pid_configuration;
    mtsFunctionRead m_mtm_pid_configuration;

    // PID_PROFILE: two full PID gain sets per arm -- "default" (passive,
    // matches what the robot uses outside of teleoperation) and
    // "bilateral" (tuned for active teleoperation, e.g. with the
    // disturbance observer on) -- loaded once from JSON file paths given
    // under "pid_profiles" in Configure(), then applied live via
    // m_psm_pid_configure/m_mtm_pid_configure (same write already used by
    // set_psm_disturbance_observer() above) whenever teleoperation
    // actually starts/stops running -- see Run() and set_pid_profile().
    mtsPIDConfiguration m_psm_pid_config_default;
    mtsPIDConfiguration m_psm_pid_config_bilateral;
    mtsPIDConfiguration m_mtm_pid_config_default;
    mtsPIDConfiguration m_mtm_pid_config_bilateral;
    bool m_pid_profiles_loaded = false;
    // which profile is currently applied -- so set_pid_profile() only
    // sends "configure" on an actual change, not every single cycle.
    // PID_PROFILE: starts true (not false) on purpose -- mtsPID's own
    // Configure() loads whatever top-level sawControllersPID-*.json each
    // arm was started with, which is currently identical to the
    // "bilateral" profile, not "default". Starting this flag at true
    // guarantees the first idle Run() cycle (mTeleopState != "ENABLED")
    // sees a mismatch against use_bilateral=false and actually pushes the
    // default profile once at startup, instead of assuming it's already
    // there and silently no-op'ing.
    bool m_using_bilateral_pid_profile = true;

    // reads one JSON file's "pid" array into config (same format/parser
    // mtsPID::Configure(filename) itself uses); no-op (leaves config
    // untouched) if filename is empty or the file can't be read/parsed --
    // see m_pid_profiles_loaded, which gates set_pid_profile() off
    // entirely if any of the four fail to load
    void load_pid_profile(const std::string & filename, mtsPIDConfiguration & config,
                           const std::string & label);

    // switches both arms' live PID gains between the "default" and
    // "bilateral" profiles above -- a no-op if profiles weren't
    // successfully loaded, or if use_bilateral matches what's already
    // applied. Called every cycle from Run() below with
    // (mTeleopState.CurrentState() == "ENABLED") -- this is deliberately
    // about whether teleoperation is actively running at all, not which
    // teleop_mode/contact state we're in within that.
    void set_pid_profile(bool use_bilateral);

    // CONFIG7: per-joint disturbance-observer residual ("error_state/
    // measured_js"), read live from the exact same PID "Controller"
    // interface/connection as m_psm_pid_configuration/m_mtm_pid_configuration
    // above -- just one more function bound to an already-connected
    // interface, no new manager JSON wiring needed (see Init()). Handed to
    // each arm's ForceSource::Configure() so it can use this as an
    // alternate force-estimation input -- see ForceSource's
    // "CONFIG7" block and set_force_estimation_source() below.
    mtsFunctionRead m_psm_pid_error_state;
    mtsFunctionRead m_mtm_pid_error_state;
    // the write side of the same "Controller" interface -- lets
    // set_psm_disturbance_observer()/set_mtm_disturbance_observer() push a
    // read-modify-write back to PID live, without needing a Python-side
    // binding for mtsPIDConfiguration (which doesn't exist in this build --
    // no sawControllersPython module). A plain bool is all Python needs to
    // pass in.
    mtsFunctionWrite m_psm_pid_configure;
    mtsFunctionWrite m_mtm_pid_configure;

    // read-modify-write use_disturbance_observer for every joint of one
    // arm's PID and push it back live via "configure" -- no restart, no
    // JSON file involved. Does nothing (SendError) if that arm's PID_config
    // connection isn't wired (see Init()/manager JSON).
    void set_psm_disturbance_observer(const bool & enable);
    void set_mtm_disturbance_observer(const bool & enable);
    void set_disturbance_observer(const bool & enable, const mtsFunctionRead & get_config,
                                   const mtsFunctionWrite & set_config, const std::string & arm_label);

    // CONFIG7: runtime switch between raw-effort-based and disturbance-
    // observer-based force estimation for both arms' ForceSources -- same
    // ergonomics as set_teleop_mode (no restart needed). A no-op for
    // either arm whose force_source wasn't configured (see
    // ForceSource::Configure()).
    void set_force_estimation_source(const bool & use_disturbance_torque);

    // status getters for the GUI to check before switching into a haptic
    // mode that depends on them -- see study_gui.py's dependency warnings.
    // Live reads, not state-table snapshots: contact_detection_configured()
    // reflects whatever Configure() actually managed to load (see its
    // try/catch above), and the PID-connection getters reflect the
    // "PSM_PID"/"MTM_PID" required interfaces' actual connection state,
    // which is only settled after the whole system finishes connecting --
    // a value cached at Configure() time would be wrong.
    void contact_detection_configured(bool & placeholder) const;
    void psm_disturbance_observer_connected(bool & placeholder) const;
    void mtm_disturbance_observer_connected(bool & placeholder) const;

    // gravity comp on, given body_servo_cf wrench, unlock (or lock, per
    // config) orientation -- used by release_mtm() (zero wrench, called
    // once on the transition out of contact)
    void command_mtm_wrench(const vct6 & force);
    void release_mtm();

    // prints current teleop_mode plus whether contact_detection actually
    // loaded a model --
    // printed once at Configure() and again on every set_teleop_mode()
    // switch, so it's always obvious in the console without querying the
    // interpreter separately. Deliberately plain std::cout, not CMN_LOG/
    // SendStatus, so it's unmissable without depending on log verbosity
    // settings or a connected interface being ready yet.
    void print_configuration_summary(void) const;

    void Init() override;

    // PID_PROFILE: only to detect mTeleopState (inherited, protected)
    // transitions in/out of "ENABLED" for set_pid_profile() -- calls
    // mtsTeleOperationPSM::Run() first and changes nothing else about
    // base-class behavior
    void Run(void) override;

    void RunCartesianTeleop() override;
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsBilateralTeleOperationPSM);

#endif // _mtsBilateralTeleOperationPSM_h
