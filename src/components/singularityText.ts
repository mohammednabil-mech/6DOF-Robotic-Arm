import { SingularityType } from '../kinematics/Singularity';

export type SingularityLanguage = 'en' | 'ar';

export const SINGULARITY_TEXT: Record<SingularityType, {
  title: string;
  concept: Record<SingularityLanguage, string>;
  formula: string;
}> = {
  wrist: {
    title: 'Wrist alignment',
    concept: {
      en: 'When the first and third wrist axes align, different wrist-joint motions can cancel. Some tool rotations then require very large joint rates.',
      ar: 'عندما يتوازى محورا المعصم الأول والثالث، قد تلغي حركات مفاصل المعصم بعضها بعضاً. عندها قد يتطلب بعض دوران الأداة سرعات مفاصل كبيرة جداً.',
    },
    formula: 'angle(z3, z5) → 0 or π',
  },
  'elbow-extended': {
    title: 'Elbow fully extended',
    concept: {
      en: 'With the arm links in a straight line, instantaneous motion perpendicular to the arm is lost and nearby directions require rapidly increasing joint speed.',
      ar: 'عندما تصطف روابط الذراع في خط مستقيم، تفقد الحركة اللحظية العمودية على الذراع، وتتطلب الاتجاهات القريبة زيادة سريعة في سرعة المفاصل.',
    },
    formula: '(O1 − O2) × (O4 − O2) → 0; angle → π',
  },
  'elbow-folded': {
    title: 'Elbow fully folded',
    concept: {
      en: 'When the forearm folds back along the upper arm, the planar arm loses an independent instantaneous motion direction.',
      ar: 'عندما ينثني الساعد بمحاذاة العضد، يفقد الذراع المستوي اتجاهاً مستقلاً للحركة اللحظية.',
    },
    formula: '(O1 − O2) × (O4 − O2) → 0; angle → 0',
  },
  shoulder: {
    title: 'Shoulder on base axis',
    concept: {
      en: 'When the wrist centre lies on the base rotation axis, rotating the base produces no first-order lateral motion of that point.',
      ar: 'عندما يقع مركز المعصم على محور القاعدة، لا ينتج دوران القاعدة حركة جانبية من الرتبة الأولى لهذه النقطة.',
    },
    formula: 'sqrt(x_wc² + y_wc²) → 0',
  },
  generic: {
    title: 'Generic Jacobian singularity',
    concept: {
      en: 'The smallest right-singular vector identifies a combination of joint rates that produces little or no Cartesian velocity. The geometric classifier is not applicable to this warning.',
      ar: 'يحدد المتجه المفرد الأيمن الأصغر مزيجاً من سرعات المفاصل ينتج سرعة ديكارتية ضئيلة أو معدومة. لا ينطبق المصنّف الهندسي على هذا التحذير.',
    },
    formula: 'J_s q̇ ≈ 0',
  },
};
