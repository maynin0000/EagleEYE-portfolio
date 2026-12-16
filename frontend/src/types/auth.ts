export interface Operator {
  operator_id: string
  operator_name: string
  organization_name: string | null
}
export interface LoginResponse {
  access_token: string
  token_type: 'bearer'
  expires_in: number
  operator: Operator
}
export interface ApiSuccess<T> {
  success: true
  data: T
}
export interface ApiFailure {
  success: false
  error: { code: string; message: string; details: unknown }
}
