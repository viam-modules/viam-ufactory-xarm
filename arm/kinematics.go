package arm

import (
	"embed"
	"encoding/json"
	"errors"
	"fmt"
	"math"
	"path"
	"strings"

	"github.com/golang/geo/r3"
	commonpb "go.viam.com/api/common/v1"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
	"google.golang.org/protobuf/encoding/protojson"
	"google.golang.org/protobuf/proto"
)

// kinematicsArtifact names the model file an arm or gripper model ships under arm/kinematics.
type kinematicsArtifact struct {
	file    string
	variant string
}

type armVariantKey struct {
	modelName   string
	armTypeCode int
}

var armKinematicsBase = map[string]kinematicsArtifact{
	ModelName6DOF: {file: "xarm6"},
	ModelName7DOF: {file: "xarm7"},
	ModelNameLite: {file: "lite6"},
	ModelName850:  {file: "uf850"},
}

// armTypeCode1305 identifies the xArm6 1305 wrist variant (SN "XI1305…").
const armTypeCode1305 = 1305

// armKinematicsVariants overrides the base entry when the detected armTypeCode matches. The
// xArm6 and its 1305 wrist share frames, limits and visuals and differ in collision meshes.
var armKinematicsVariants = map[armVariantKey]kinematicsArtifact{
	{ModelName6DOF, armTypeCode1305}: {file: "xarm6_1305", variant: "1305"},
}

func resolveArmKinematicsArtifact(modelName string, detected detectedArm) (kinematicsArtifact, error) {
	if v, ok := armKinematicsVariants[armVariantKey{modelName, detected.armTypeCode}]; ok {
		return v, nil
	}
	if base, ok := armKinematicsBase[modelName]; ok {
		return base, nil
	}
	return kinematicsArtifact{}, fmt.Errorf("no kinematics artifact for xarm model %s", modelName)
}

var gripperKinematicsBase = map[string]kinematicsArtifact{
	ModelNameGripper:           {file: "xarm_gripper"},
	ModelNameGripperLite:       {file: "uflite_gripper"},
	ModelNameVacuumGripper:     {file: "vacuum_gripper"},
	ModelNameVacuumGripperLite: {file: "lite_vacuum_gripper"},
}

func resolveGripperKinematicsArtifact(modelName string) (kinematicsArtifact, error) {
	if base, ok := gripperKinematicsBase[modelName]; ok {
		return base, nil
	}
	return kinematicsArtifact{}, fmt.Errorf("no kinematics artifact for gripper model %s", modelName)
}

// kinematicsFiles is the model files and the meshes they point at, built into the binary so a
// module started straight from the build directory finds them without a module root.
//
//go:embed kinematics meshes 3d_models
var kinematicsFiles embed.FS

// readKinematics reads a shipped model file as the message, with every mesh it names filled in
// from the embedded files, since rdk's reader only takes a path on disk.
func readKinematics(file string) (*commonpb.KinematicModel, error) {
	name := path.Join("kinematics", file+".json")
	data, err := kinematicsFiles.ReadFile(name)
	if err != nil {
		return nil, err
	}
	pb := &commonpb.KinematicModel{}
	if err := protojson.Unmarshal(data, pb); err != nil {
		return nil, fmt.Errorf("%s: %w", name, err)
	}
	dir := path.Dir(name)
	for _, link := range pb.GetLinks() {
		for _, g := range link.GetCollision() {
			if err := readMesh(g.GetMesh(), dir); err != nil {
				return nil, fmt.Errorf("%s link %q: %w", name, link.GetId(), err)
			}
		}
		for _, g := range link.GetVisual() {
			if err := readMesh(g.GetMesh(), dir); err != nil {
				return nil, fmt.Errorf("%s link %q: %w", name, link.GetId(), err)
			}
		}
	}
	for _, joint := range pb.GetJoints() {
		if err := readMesh(joint.GetGeometry().GetMesh(), dir); err != nil {
			return nil, fmt.Errorf("%s joint %q: %w", name, joint.GetId(), err)
		}
	}
	return pb, nil
}

// readMesh fills in a mesh that names a file by a path relative to the model file. The content
// type comes from the extension when the file does not give one, as rdk's reader has it.
func readMesh(mesh *commonpb.Mesh, dir string) error {
	if mesh == nil || len(mesh.GetMesh()) > 0 {
		return nil
	}
	source := mesh.GetOriginalFileSourcePathDiagnostic()
	if source == "" {
		return errors.New("mesh has neither bytes nor a source path")
	}
	data, err := kinematicsFiles.ReadFile(path.Join(dir, source))
	if err != nil {
		return err
	}
	mesh.Mesh = data
	if mesh.GetContentType() == "" {
		mesh.ContentType = strings.TrimPrefix(path.Ext(source), ".")
	}
	return nil
}

// loadKinematics reads a shipped kinematic model file as a model named for the resource, with
// its meshes read from beside it, after applying each edit to the message in turn.
func loadKinematics(file, resourceName string, edits ...func(*commonpb.KinematicModel) error) (*referenceframe.SimpleModel, error) {
	pb, err := readKinematics(file)
	if err != nil {
		return nil, err
	}
	for _, edit := range edits {
		if err := edit(pb); err != nil {
			return nil, fmt.Errorf("%s: %w", file, err)
		}
	}
	model, err := referenceframe.ModelFromProto(pb, resourceName)
	if err != nil {
		return nil, fmt.Errorf("%s: %w", file, err)
	}
	sm, ok := model.(*referenceframe.SimpleModel)
	if !ok {
		return nil, fmt.Errorf("%s loaded as a %T, which cannot carry limits", file, model)
	}
	return sm, nil
}

// defaultMeshDecimationRatio is the share of a collision mesh's triangles kept when the config
// does not say, the ratio the module has always applied.
const defaultMeshDecimationRatio = 0.1

// minTriangles is the fewest triangles the decimator will produce, a box.
const minTriangles = 12

// decimateCollisions replaces each collision mesh with a conservative hull of at most the given
// share of its triangles, the i-th ratio for the i-th link in file order, whether or not that
// link has a mesh, and the default past the end of the list or where the list says 0. A ratio
// of 1 keeps every triangle. The hull contains the mesh, so planning against it is never less
// safe, and far cheaper.
func decimateCollisions(ratios []float64) func(*commonpb.KinematicModel) error {
	return func(pb *commonpb.KinematicModel) error {
		if len(ratios) > len(pb.GetLinks()) {
			return fmt.Errorf("%d mesh decimation ratios for a model with %d links", len(ratios), len(pb.GetLinks()))
		}
		return decimateLinks(pb, func(i int) float64 {
			if i < len(ratios) && ratios[i] > 0 {
				return ratios[i]
			}
			return defaultMeshDecimationRatio
		})
	}
}

// decimateAllCollisions is decimateCollisions with one ratio for every link, the default at 0.
func decimateAllCollisions(ratio float64) func(*commonpb.KinematicModel) error {
	if ratio <= 0 {
		ratio = defaultMeshDecimationRatio
	}
	return func(pb *commonpb.KinematicModel) error {
		return decimateLinks(pb, func(int) float64 { return ratio })
	}
}

func decimateLinks(pb *commonpb.KinematicModel, ratioFor func(link int) float64) error {
	for i, link := range pb.GetLinks() {
		for j, g := range link.GetCollision() {
			if g.GetMesh() == nil {
				continue
			}
			if err := decimateMesh(g.GetMesh(), ratioFor(i)); err != nil {
				return fmt.Errorf("link %q collision %d: %w", link.GetId(), j, err)
			}
		}
	}
	return nil
}

// decimateMesh rewrites the mesh as PLY even when it keeps every triangle, since rdk labels
// every mesh it serves through GetGeometries as PLY no matter what bytes it holds, and the
// shipped files are STL.
func decimateMesh(mesh *commonpb.Mesh, ratio float64) error {
	m, err := spatialmath.NewMeshFromProto(spatialmath.NewZeroPose(), mesh, "")
	if err != nil {
		return err
	}
	before := len(m.Triangles())
	if target := max(int(math.Ceil(ratio*float64(before))), minTriangles); ratio < 1 && target < before {
		if m, err = m.ConservativeDecimate(target); err != nil {
			return err
		}
	}
	mesh.Mesh = m.TrianglesToPLYBytes(false)
	mesh.ContentType = "ply"
	// the bytes no longer match the file the path names, so the path says what they are
	if source := mesh.GetOriginalFileSourcePathDiagnostic(); source != "" {
		mesh.OriginalFileSourcePathDiagnostic = proto.String(strings.TrimSuffix(source, path.Ext(source)) + ".ply")
	}
	return nil
}

// validateMeshDecimationRatios checks each ratio is in [0, 1], with 0 standing for the default
// and 1 keeping every triangle.
func validateMeshDecimationRatios(ratios []float64) error {
	for i, r := range ratios {
		if r < 0 || r > 1 || math.IsNaN(r) {
			return fmt.Errorf("mesh decimation ratio %d must be in [0, 1], got %v", i, r)
		}
	}
	return nil
}

// boxCollisions replaces every collision mesh in the model with the box that bounds its
// vertices, placed where the mesh was and labelled as it was, which keeps planning as cheap as
// it was with the hand authored boxes and the served model small. A geometry that is not a mesh
// is left alone.
func boxCollisions(pb *commonpb.KinematicModel) error {
	box := func(g *commonpb.Geometry) (*commonpb.Geometry, error) {
		if g.GetMesh() == nil {
			return g, nil
		}
		mesh, err := spatialmath.NewMeshFromProto(spatialmath.NewPoseFromProtobuf(g.GetCenter()), g.GetMesh(), g.GetLabel())
		if err != nil {
			return nil, err
		}
		lo := r3.Vector{X: math.Inf(1), Y: math.Inf(1), Z: math.Inf(1)}
		hi := lo.Mul(-1)
		for _, tri := range mesh.Triangles() {
			for _, pt := range tri.Points() {
				lo = r3.Vector{X: math.Min(lo.X, pt.X), Y: math.Min(lo.Y, pt.Y), Z: math.Min(lo.Z, pt.Z)}
				hi = r3.Vector{X: math.Max(hi.X, pt.X), Y: math.Max(hi.Y, pt.Y), Z: math.Max(hi.Z, pt.Z)}
			}
		}
		center := spatialmath.NewPoseFromPoint(lo.Add(hi).Mul(0.5))
		bounds, err := spatialmath.NewBox(spatialmath.Compose(mesh.Pose(), center), hi.Sub(lo), g.GetLabel())
		if err != nil {
			return nil, err
		}
		return bounds.ToProtobuf(), nil
	}
	for _, link := range pb.GetLinks() {
		for i, g := range link.GetCollision() {
			boxed, err := box(g)
			if err != nil {
				return fmt.Errorf("link %q collision %d: %w", link.GetId(), i, err)
			}
			link.Collision[i] = boxed
		}
	}
	for _, joint := range pb.GetJoints() {
		if joint.GetGeometry() == nil {
			continue
		}
		boxed, err := box(joint.GetGeometry())
		if err != nil {
			return fmt.Errorf("joint %q geometry: %w", joint.GetId(), err)
		}
		joint.Geometry = boxed
	}
	return nil
}

// makeGeometryModel builds a zero-DoF kinematics model whose links carry geoms.
// Each geometry gets its own link, chained parent-to-child, because a link
// config holds at most one geometry.
//
// The config is marshalled into OriginalFile before being parsed. RDK forwards a
// model over GetKinematics only when ModelConfig().OriginalFile is set (see
// referenceframe.KinematicModelToProtobuf); without it the response carries no
// kinematics data, the caller reconstructs an empty model, and the gripper lands
// in the frame system with nothing to collide against.
func makeGeometryModel(name string, geoms []spatialmath.Geometry) (referenceframe.Model, error) {
	if len(geoms) == 0 {
		return nil, fmt.Errorf("no geometries to build a kinematics model for %s", name)
	}

	cfg := &referenceframe.ModelConfigJSON{Name: name}
	parent := referenceframe.World
	for _, geom := range geoms {
		frame, err := referenceframe.NewStaticFrameWithGeometry(geom.Label(), spatialmath.NewZeroPose(), geom)
		if err != nil {
			return nil, err
		}
		link, err := referenceframe.NewLinkConfig(frame)
		if err != nil {
			return nil, err
		}
		link.Parent = parent
		parent = geom.Label()
		cfg.Links = append(cfg.Links, *link)
	}

	raw, err := json.Marshal(cfg)
	if err != nil {
		return nil, err
	}
	cfg.OriginalFile = &referenceframe.ModelFile{Bytes: raw, Extension: kinematicsSourceJSON}

	return cfg.ParseConfig(name)
}

// wantsMesh reads the use_collision_meshes choice. use_urdfs used to make the same choice, so a
// config that still sets it and not use_collision_meshes gets what it asked for rather than a silent
// fall back to the boxes, and a warning either way.
func wantsMesh(conf resource.Config, collisionMeshes bool, logger logging.Logger) bool {
	if conf.Attributes.Has("use_urdfs") {
		logger.Warn("use_urdfs is now use_collision_meshes, set that instead")
		if !conf.Attributes.Has("use_collision_meshes") {
			return conf.Attributes.Bool("use_urdfs", false)
		}
	}
	return collisionMeshes
}

// newGripperKinematics builds the model a gripper reports to the frame system. With useMesh set
// it is the shipped model file with its collision mesh decimated at ratio, nil meaning the
// default, and each edit applied after that. Otherwise it carries the hand authored bounding
// boxes boxGeoms produces, and the edits do not apply.
func newGripperKinematics(
	modelName string,
	useMesh bool,
	ratio *float64,
	boxGeoms func() ([]spatialmath.Geometry, error),
	edits ...func(*commonpb.KinematicModel) error,
) (referenceframe.Model, error) {
	if useMesh {
		r := defaultMeshDecimationRatio
		if ratio != nil {
			r = *ratio
		}
		return loadGripperModel(modelName, append([]func(*commonpb.KinematicModel) error{decimateAllCollisions(r)}, edits...)...)
	}
	geoms, err := boxGeoms()
	if err != nil {
		return nil, err
	}
	return makeGeometryModel(modelName, geoms)
}

// loadGripperModel reads the gripper's shipped model file, named for the gripper model, with
// each edit applied.
func loadGripperModel(modelName string, edits ...func(*commonpb.KinematicModel) error) (referenceframe.Model, error) {
	artifact, err := resolveGripperKinematicsArtifact(modelName)
	if err != nil {
		return nil, err
	}
	return loadKinematics(artifact.file, modelName, edits...)
}

// vacuumTube appends the suction tube, whose length is set per deployment, to a vacuum
// gripper's model as a thin box past the TCP, so the model the frame system plans with carries
// it and not only the geometries the gripper reports.
func vacuumTube(lengthMM float64) func(*commonpb.KinematicModel) error {
	return func(pb *commonpb.KinematicModel) error {
		if lengthMM <= 0 {
			return nil
		}
		tip, err := leafLink(pb)
		if err != nil {
			return err
		}
		tube, err := spatialmath.NewBox(
			spatialmath.NewPoseFromPoint(r3.Vector{Z: lengthMM / 2}),
			r3.Vector{X: 5, Y: 5, Z: lengthMM}, vacuumTubeLabel)
		if err != nil {
			return err
		}
		pb.Links = append(pb.Links, &commonpb.KinematicLink{
			Id:        vacuumTubeLabel,
			Parent:    tip,
			Pose:      &commonpb.LinkPose{},
			Collision: []*commonpb.Geometry{tube.ToProtobuf()},
		})
		return nil
	}
}

const vacuumTubeLabel = "vacuum-gripper-tube"

// gripperFingersFile is the standard gripper's model with its jaw as a joint, served when
// moving_fingers is set. The fingers branch off the base beside the TCP, so the file names
// link_tcp as its output frame.
const gripperFingersFile = "xarm_gripper_fingers"

// caseBoxBody swaps the base link's mesh for the hand authored case box and moves the model into
// the box model's frame, mount face a case length behind the origin and the output frame at the
// origin, so a config written for the boxes keeps its TCP when the fingers start moving.
func caseBoxBody(submodel string) func(*commonpb.KinematicModel) error {
	return func(pb *commonpb.KinematicModel) error {
		size := standardGripperCaseSize(submodel)
		box, err := spatialmath.NewBox(spatialmath.NewPoseFromPoint(r3.Vector{Z: size.Z / 2}), size, standardGripperCaseLabel)
		if err != nil {
			return err
		}
		found := 0
		for _, link := range pb.GetLinks() {
			switch link.GetId() {
			case "world_joint":
				link.Pose = &commonpb.LinkPose{Translation: &commonpb.Vector3{Z: -size.Z}}
			case "xarm_gripper_base_link":
				link.Collision = []*commonpb.Geometry{box.ToProtobuf()}
			case "joint_tcp":
				link.Pose = &commonpb.LinkPose{Translation: &commonpb.Vector3{Z: size.Z}}
			default:
				continue
			}
			found++
		}
		if found != 3 {
			return fmt.Errorf("%s has %d of the three links the case box edit rewrites", gripperFingersFile, found)
		}
		return nil
	}
}

// leafLink names the one link nothing hangs off, the model's TCP.
func leafLink(pb *commonpb.KinematicModel) (string, error) {
	parents := map[string]bool{}
	for _, l := range pb.GetLinks() {
		parents[l.GetParent()] = true
	}
	for _, j := range pb.GetJoints() {
		parents[j.GetParent()] = true
	}
	var leaves []string
	for _, l := range pb.GetLinks() {
		if !parents[l.GetId()] {
			leaves = append(leaves, l.GetId())
		}
	}
	if len(leaves) != 1 {
		return "", fmt.Errorf("model %q has %d leaf links, want one", pb.GetName(), len(leaves))
	}
	return leaves[0], nil
}
