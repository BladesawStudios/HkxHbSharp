using System.Numerics;

namespace HkxHbSharp;

/// <summary>
/// Evaluates a helper-bone rig against a pose: reads each driver bone's swing, twist and movement against its base, runs
/// them through the curves, sums the curves into outputs, builds the pose-driven transforms from those, and writes them over
/// the driven bones.
/// </summary>
/// <remarks>
/// Ported from Marrow's solver and, like it, not checked against the game: the swing-twist convention and the order the
/// bend and roll rotations combine in are inferred from the file's shape. How a driven bone takes what it is given is
/// read from the rigs: their poses reproduce the bind pose on their own, so a driven channel comes from the pose. Matrices are row-vector, <c>System.Numerics</c>'s way, so a child's world is local * parent.
/// </remarks>
public sealed class HelperBoneSolver
{
    private readonly float[] _roll;
    private readonly float[] _bendH;
    private readonly float[] _bendV;
    private readonly Vector3[] _moved;
    private readonly float[] _curves;
    private readonly float[] _outputs;
    private readonly bool[] _poseValid;

    // What each pose adds to its authored rest: the turn the bend and roll channels make, and the shift the translation
    // channels make.
    private readonly Quaternion[] _poseTurn;
    private readonly Vector3[] _poseShift;

    // Which bones of the pose were supplied; empty means all of them. Set by <see cref="Evaluate"/>.
    private bool[] _available = [];

    public HelperBoneData Data { get; }

    /// <summary>For inspection: a driver's last roll, horizontal bend and vertical bend, in radians.</summary>
    public (float Roll, float BendH, float BendV) DriverAngles(int driver) => (_roll[driver], _bendH[driver], _bendV[driver]);

    /// <summary>For inspection: what a pose-driven transform last added, as a turn and a shift.</summary>
    public (Quaternion Turn, Vector3 Shift, bool Valid) PoseResult(int pose) => (_poseTurn[pose], _poseShift[pose], _poseValid[pose]);

    public HelperBoneSolver(HelperBoneData data)
    {
        Data = data ?? throw new ArgumentNullException(nameof(data));
        _roll = new float[data.DriverBones.Count];
        _bendH = new float[data.DriverBones.Count];
        _bendV = new float[data.DriverBones.Count];
        _moved = new Vector3[data.DriverBones.Count];
        _curves = new float[data.ConnectionCurves.Count];
        _outputs = new float[data.Outputs.Count];
        _poseValid = new bool[data.PoseDrivens.Count];
        _poseTurn = new Quaternion[data.PoseDrivens.Count];
        _poseShift = new Vector3[data.PoseDrivens.Count];
    }

    private bool Has(int bone) => bone >= 0 && (_available.Length == 0 ? true : bone < _available.Length && _available[bone]);

    /// <summary>
    /// Solves the rig in place. <paramref name="transforms"/> holds the bones' world matrices numbered as
    /// <see cref="HelperBoneData.Bones"/> numbers them; the driven ones are overwritten.
    /// </summary>
    /// <param name="available">
    /// Which of those bones were really supplied. A rig can name bones its host does not have - an armour's helper bones
    /// read the body it is worn on (<c>Link:Waist</c>), which the armour alone lacks. A driver on a missing bone reads as
    /// at rest, and a pose anchored to one drives nothing, so the bones stay where the animation has them rather than
    /// being posed from a matrix that was never there. Null or empty means every bone is there.
    /// </param>
    public void Solve(Matrix4x4[] transforms, bool[]? available = null)
    {
        Evaluate(transforms, available);

        Matrix4x4[] animated = (Matrix4x4[])transforms.Clone();
        foreach (DrivenBone driven in Data.DrivenBones) Drive(driven, animated, transforms);
    }

    /// <summary>
    /// Reads the drivers from a pose and works out what every pose-driven transform adds, without touching any bone. The
    /// driven bones are then taken one at a time with <see cref="Drive"/>, which lets a host with more bones than this
    /// rig names carry the rest of its skeleton along between them.
    /// </summary>
    public void Evaluate(Matrix4x4[] transforms, bool[]? available = null)
    {
        if (transforms == null) throw new ArgumentNullException(nameof(transforms));
        _available = available ?? [];

        for (int d = 0; d < Data.DriverBones.Count; d++) ReadDriver(d, transforms);

        for (int c = 0; c < Data.ConnectionCurves.Count; c++)
        {
            ConnectionCurve curve = Data.ConnectionCurves[c];
            float input = 0f;
            if (curve.DriverBoneId >= 0 && curve.DriverBoneId < Data.DriverBones.Count)
                input = curve.Attr switch
                {
                    DriverAttribute.Roll => _roll[curve.DriverBoneId],
                    DriverAttribute.BendH => _bendH[curve.DriverBoneId],
                    DriverAttribute.BendV => _bendV[curve.DriverBoneId],
                    DriverAttribute.TranslateX => _moved[curve.DriverBoneId].X,
                    DriverAttribute.TranslateY => _moved[curve.DriverBoneId].Y,
                    DriverAttribute.TranslateZ => _moved[curve.DriverBoneId].Z,
                    _ => 0f,
                };
            // Position curves are keyed over ±0.1 for bones that sit metres out; the horse reins only reach their bind pose if they run on past the keys.
            _curves[c] = HermiteCurve.Evaluate(curve.Keys, input, extend: curve.Attr >= DriverAttribute.TranslateX);
        }

        for (int o = 0; o < Data.Outputs.Count; o++)
        {
            float sum = 0f;
            foreach (int id in Data.Outputs[o].ConnectionCurveIds)
                if (id >= 0 && id < _curves.Length) sum += _curves[id];
            _outputs[o] = sum;
        }

        for (int p = 0; p < Data.PoseDrivens.Count; p++) BuildPose(p, Data.PoseDrivens[p], out _poseValid[p]);
    }

    /// <summary>A driver's roll, bends and movement, from where it is relative to its base bone.</summary>
    private void ReadDriver(int d, Matrix4x4[] transforms)
    {
        DriverBone driver = Data.DriverBones[d];
        _roll[d] = _bendH[d] = _bendV[d] = 0f;
        _moved[d] = Vector3.Zero;

        if (driver.BoneId >= transforms.Length || driver.BaseBoneId >= transforms.Length
            || !Has(driver.BoneId) || !Has(driver.BaseBoneId)) return;
        if (!Matrix4x4.Invert(transforms[driver.BaseBoneId], out Matrix4x4 baseInverse)) return;

        Matrix4x4.Decompose(transforms[driver.BoneId] * baseInverse, out _, out Quaternion relative, out Vector3 position);
        _moved[d] = position - driver.BaseTranslate;
        Quaternion delta = Quaternion.Normalize(Quaternion.Inverse(driver.BaseRotate) * Quaternion.Normalize(relative));

        Vector3 aim = Vector3.Normalize(driver.AimAxis);
        Vector3 up = Vector3.Normalize(driver.UpAxis);
        Vector3 side = Vector3.Normalize(Vector3.Cross(aim, up));

        // Twist is the part of the rotation about the aim axis; swing is what is left.
        Vector3 vector = new(delta.X, delta.Y, delta.Z);
        Quaternion twist = new(Vector3.Dot(vector, aim) * aim, delta.W);
        twist = twist.LengthSquared() > 1e-8f ? Quaternion.Normalize(twist) : Quaternion.Identity;

        float roll = 2f * MathF.Atan2(Vector3.Dot(new Vector3(twist.X, twist.Y, twist.Z), aim), twist.W);
        if (roll > MathF.PI) roll -= 2f * MathF.PI;
        if (roll < -MathF.PI) roll += 2f * MathF.PI;
        _roll[d] = roll;

        Quaternion swing = Quaternion.Normalize(delta * Quaternion.Inverse(twist));
        Vector3 swung = Vector3.Transform(aim, swing);
        // Right-handed angles, the way BuildPose turns by them: a turn of +a about the up axis tips the aim axis towards -side, a turn of +a about the side axis tips it towards +up.
        _bendH[d] = MathF.Atan2(-Vector3.Dot(swung, side), Vector3.Dot(swung, aim));
        _bendV[d] = MathF.Atan2(Vector3.Dot(swung, up), Vector3.Dot(swung, aim));
    }

    private void BuildPose(int index, PoseDriven pose, out bool valid)
    {
        _poseTurn[index] = Quaternion.Identity;
        _poseShift[index] = Vector3.Zero;

        // A pose anchored to a bone that is not there cannot be placed; one with no base bone is placed at the origin.
        valid = pose.BaseBoneId < 0 || Has(pose.BaseBoneId);
        if (!valid) return;

        Vector3 aim = Vector3.Normalize(pose.AimAxis);
        Vector3 up = Vector3.Normalize(pose.UpAxis);
        Vector3 side = Vector3.Normalize(Vector3.Cross(aim, up));

        _poseTurn[index] = Quaternion.CreateFromAxisAngle(up, Channel(pose.BendH))
                         * Quaternion.CreateFromAxisAngle(side, Channel(pose.BendV))
                         * Quaternion.CreateFromAxisAngle(aim, Channel(pose.Roll));
        _poseShift[index] = new Vector3(Channel(pose.TranslateX), Channel(pose.TranslateY), Channel(pose.TranslateZ));
    }

    /// <summary>
    /// Poses one driven bone in <paramref name="current"/>. A pose places the bone against its base bone: in the bind pose the driven bones of the
    /// Link body, armor and Light Dragon rigs sit at <c>R(BaseRotate) * T(BaseTranslate) * base</c>. The bend and roll channels turn it from there, and
    /// the translate channels shift it along the base bone's axes, the frame the position drivers are measured in. So a channel a pose drives is taken from the pose, not from the animation: a shoulder pad
    /// that hangs under the clavicle in the skeleton still follows the arm, as the rig says. The channel no pose drives (a skirt bone's position, say)
    /// stays as the animation has it, carried to where the pose's base bone is now.
    /// </summary>
    /// <param name="animated">The pose as the animation left it, before any bone was driven.</param>
    /// <param name="current">The pose as it stands, with the bones driven so far and what hangs from them already moved.</param>
    public void Drive(DrivenBone driven, Matrix4x4[] animated, Matrix4x4[] current)
    {
        if (driven.BoneId < 0 || driven.BoneId >= current.Length || !Has(driven.BoneId)) return;

        bool rotates = driven.RotateDrivenType == 0 && driven.RotateDrivenId >= 0 && driven.RotateDrivenId < _poseValid.Length && _poseValid[driven.RotateDrivenId];
        bool translates = driven.TranslateDrivenType == 0 && driven.TranslateDrivenId >= 0 && driven.TranslateDrivenId < _poseValid.Length && _poseValid[driven.TranslateDrivenId];
        if (!rotates && !translates) return;

        // What the animation has, carried onto the base bone as it stands now: the channel no pose drives keeps this.
        int seed = Data.PoseDrivens[rotates ? driven.RotateDrivenId : driven.TranslateDrivenId].BaseBoneId;
        Matrix4x4 animatedBase = Base(animated, seed), currentBase = Base(current, seed);
        if (!Matrix4x4.Invert(animatedBase, out Matrix4x4 animatedInverse)) return;
        Matrix4x4 carried = animated[driven.BoneId] * animatedInverse * currentBase;
        if (!Matrix4x4.Decompose(carried, out Vector3 scale, out Quaternion rotation, out Vector3 translation)) return;

        if (rotates)
        {
            Matrix4x4 frame = PoseWorld(driven.RotateDrivenId, current);
            if (Matrix4x4.Decompose(frame, out _, out Quaternion r, out _)) rotation = Quaternion.Normalize(r);
        }

        if (translates)
            translation = PoseWorld(driven.TranslateDrivenId, current).Translation;

        current[driven.BoneId] = Matrix4x4.CreateScale(scale) * Matrix4x4.CreateFromQuaternion(rotation) * Matrix4x4.CreateTranslation(translation);
    }

    private static Matrix4x4 Base(Matrix4x4[] transforms, int bone) =>
        bone >= 0 && bone < transforms.Length ? transforms[bone] : Matrix4x4.Identity;

    /// <summary>Where a pose puts its bone: turned by the bend and roll channels and its own rotation, at its own offset plus the shift, on the base bone.</summary>
    private Matrix4x4 PoseWorld(int poseId, Matrix4x4[] current)
    {
        PoseDriven pose = Data.PoseDrivens[poseId];
        Matrix4x4 local = Matrix4x4.CreateFromQuaternion(_poseTurn[poseId])
                        * Matrix4x4.CreateFromQuaternion(Quaternion.Normalize(pose.BaseRotate))
                        * Matrix4x4.CreateTranslation(pose.BaseTranslate + _poseShift[poseId]);
        return local * Base(current, pose.BaseBoneId);
    }

    private float Channel(ChannelBinding binding)
        => binding.IsBound ? (binding.OutputId >= 0 && binding.OutputId < _outputs.Length ? _outputs[binding.OutputId] : 0f) : binding.Constant;
}
