# RobotFinance

Simulacion local de la administracion financiera de un brazo robotico: servicios,
ingresos, inventario, compra autonoma de materiales y certificacion NFT.

## Flujo demostrado

1. El cliente paga RBT al robot.
2. El robot registra el ingreso y crea el servicio.
3. El contrato evalua el stock y el patrimonio.
4. El robot autoriza y ejecuta la compra necesaria.
5. `RobotFinance` transfiere RBT reales de la wallet del robot al proveedor,
   usando la aprobacion ERC-20 previa.
6. Se registran gasto, movimiento financiero e inventario actualizado.
7. El servicio se finaliza y el cliente recibe su NFT.

## Ejecutar en local

En una primera terminal:

```powershell
npx.cmd hardhat node
```

En una segunda terminal:

```powershell
npx.cmd hardhat run scripts/deploy.ts --network localhost
npx.cmd hardhat run scripts/simulation.ts --network localhost
```

Cada despliegue actualiza `deployments.json`. Debe redeplegarse antes de ejecutar
la simulacion cuando cambien los contratos o se reinicie el nodo local.

## Verificacion automatizada

```powershell
npm.cmd test
```

La prueba cubre compra exitosa, inventario suficiente, material inexistente,
fondos insuficientes y asociacion/propiedad del NFT.
## Flujo local web → robot → NFT

1. Inicia `npx hardhat node` y ejecuta el despliegue sobre `localhost`.
2. El despliegue reparte **2,000 RBT** a las primeras cinco cuentas de prueba y registra sus direcciones en `deployments.json`.
3. La web registra el pedido en el backend tras confirmar el pago RBT.
4. El cliente del robot debe avisar al backend al iniciar y terminar el dibujo:

```powershell
Invoke-RestMethod -Method Post http://127.0.0.1:3000/job/JOB_ID/status `
  -ContentType 'application/json' -Body '{"status":"in_progress","robot":"xArm 6","marker":"Negro"}'

Invoke-RestMethod -Method Post http://127.0.0.1:3000/job/JOB_ID/status `
  -ContentType 'application/json' -Body '{"status":"completed","robot":"xArm 6","marker":"Negro"}'
```

Al completar, Flask guarda metadata local en `backend/nft_storage/metadata`, ejecuta `scripts/finalize-order.ts` y devuelve el NFT al historial de la web. El nodo Hardhat debe seguir encendido para emitir el NFT.

## Finanzas autónomas de demostración

El despliegue registra los materiales `Papel A4` y `Marcador negro` con stock inicial bajo y autoriza a `RobotFinance` a gastar RBT desde la wallet del robot. Al finalizar cada retrato, `finalize-order.ts` consume una unidad de cada material y compra automáticamente la diferencia hasta el stock mínimo; el pago se transfiere a `supplierWallet`.

Cada cinco servicios también se realiza un pago de mantenimiento preventivo de 20 RBT a `maintenanceWallet`. La web lo muestra en `/finanzas` y conserva los movimientos relacionados dentro del historial del pedido.
